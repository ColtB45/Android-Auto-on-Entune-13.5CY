/*
 * aa-app -- minimal Android Auto head unit for the Panasonic 13.5CY.
 *
 * Target: DRA74x (Cortex-A15, ARMv7-A), QNX Neutrino 6.5.0 SP1.
 *
 * Milestone 1 (done): AOAP handshake, TLS 1.2 session, control channel,
 * version exchange, service discovery.
 *
 * Milestone 2 (this build): advertise a video sink (H.264 baseline,
 * 800x480@30) and a capacitive touch input source, answer channel open /
 * setup / start, send the projected video-focus notification, ack every
 * video frame, and dump the H.264 stream to /map/video.h264 so the decode
 * path can be validated offline before the display pipeline exists.
 *
 * Layers, bottom to top:
 *
 *   libusb_qnx.c        libusb-1.0 shim over the QNX USB DDK (libusbdi)
 *   aasdk::usb          USBHub hotplug -> AOAP accessory query chain
 *   AOAPDevice          claim interface 0, bulk IN/OUT endpoints
 *   USBTransport        framed bulk transport
 *   Cryptor             TLS 1.2 via the mbedTLS-backed SSLWrapper
 *   Messenger           channel multiplexing / framing
 *   ControlServiceChannel  version, handshake, auth, service discovery
 *   VideoMediaSinkService / InputSourceService  per-channel services
 *
 * Threads:
 *   main        sets everything up, then waits
 *   usb         pumps libusb_handle_events() so URB completions fire
 *   asio        runs the aasdk io_service (strands, promises, transports)
 */

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstdarg>
#include <dirent.h>
#include <dlfcn.h>
#include <functional>
#include <setjmp.h>
#include <signal.h>
#include <ucontext.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <pthread.h>
#include <sys/asoundlib.h>
#include <sys/select.h>
#include <sys/stat.h>
#include <unistd.h>

#include <boost/asio.hpp>
#include <libusb.h>

#include <aasdk/Channel/Control/ControlServiceChannel.hpp>
#include <aasdk/Channel/InputSource/InputSourceService.hpp>
#include <aasdk/Channel/MediaPlaybackStatus/MediaPlaybackStatusService.hpp>
#include <aasdk/Channel/MediaSink/Audio/AudioMediaSinkService.hpp>
#include <aasdk/Channel/MediaSink/Video/VideoMediaSinkService.hpp>
#include <aasdk/Channel/MediaSource/MediaSourceService.hpp>
#include <aasdk/Channel/SensorSource/SensorSourceService.hpp>
#include <aasdk/Common/Data.hpp>
#include <aasdk/Common/ModernLogger.hpp>
#include <aasdk/Error/Error.hpp>
#include <aasdk/Messenger/ChannelId.hpp>
#include <aasdk/Messenger/Cryptor.hpp>
#include <aasdk/Messenger/Message.hpp>
#include <aasdk/Messenger/MessageId.hpp>
#include <aasdk/Messenger/MessageInStream.hpp>
#include <aasdk/Messenger/MessageType.hpp>
#include <aasdk/Messenger/EncryptionType.hpp>
#include <aasdk/Messenger/MessageOutStream.hpp>
#include <aasdk/Messenger/Messenger.hpp>
#include <aasdk/Transport/SSLWrapper.hpp>
#include <aasdk/Transport/USBTransport.hpp>
#include <aasdk/USB/AOAPDevice.hpp>
#include <aasdk/USB/AccessoryModeQueryChainFactory.hpp>
#include <aasdk/USB/AccessoryModeQueryFactory.hpp>
#include <aasdk/USB/USBHub.hpp>
#include <aasdk/USB/USBWrapper.hpp>

#include <aap_protobuf/service/Service.pb.h>
#include <aap_protobuf/service/control/message/AuthResponse.pb.h>
#include <aap_protobuf/service/control/message/ChannelOpenRequest.pb.h>
#include <aap_protobuf/service/control/message/ChannelOpenResponse.pb.h>
#include <aap_protobuf/service/control/message/ServiceDiscoveryResponse.pb.h>
#include <aap_protobuf/service/inputsource/InputSourceService.pb.h>
#include <aap_protobuf/service/inputsource/message/InputReport.pb.h>
#include <aap_protobuf/service/inputsource/message/TouchEvent.pb.h>
#include <aap_protobuf/service/inputsource/message/TouchScreenType.pb.h>
#include <aap_protobuf/service/media/shared/message/Config.pb.h>
#include <aap_protobuf/service/media/shared/message/MediaCodecType.pb.h>
#include <aap_protobuf/service/media/shared/message/AudioConfiguration.pb.h>
#include <aap_protobuf/service/media/sink/MediaSinkService.pb.h>
#include <aap_protobuf/service/media/sink/message/AudioStreamType.pb.h>
#include <aap_protobuf/service/media/sink/message/DisplayType.pb.h>
#include <aap_protobuf/service/media/sink/message/KeyBindingResponse.pb.h>
#include <aap_protobuf/service/media/sink/message/VideoCodecResolutionType.pb.h>
#include <aap_protobuf/service/media/sink/message/VideoFrameRateType.pb.h>
#include <aap_protobuf/service/media/source/MediaSourceService.pb.h>
#include <aap_protobuf/service/media/source/message/Ack.pb.h>
#include <aap_protobuf/service/media/source/message/MicrophoneRequest.pb.h>
#include <aap_protobuf/service/media/source/message/MicrophoneResponse.pb.h>
#include <aap_protobuf/service/mediaplayback/MediaPlaybackStatusService.pb.h>
#include <aap_protobuf/service/mediaplayback/message/MediaPlaybackMetadata.pb.h>
#include <aap_protobuf/service/mediaplayback/message/MediaPlaybackStatus.pb.h>
#include <aap_protobuf/service/media/video/message/VideoFocusMode.pb.h>
#include <aap_protobuf/service/media/video/message/VideoFocusNotification.pb.h>
#include <aap_protobuf/service/sensorsource/SensorSourceService.pb.h>
#include <aap_protobuf/service/sensorsource/message/DrivingStatus.pb.h>
#include <aap_protobuf/service/sensorsource/message/NightModeData.pb.h>
#include <aap_protobuf/service/sensorsource/message/Sensor.pb.h>
#include <aap_protobuf/service/sensorsource/message/SensorBatch.pb.h>
#include <aap_protobuf/service/sensorsource/message/SensorRequest.pb.h>
#include <aap_protobuf/service/sensorsource/message/SensorStartResponseMessage.pb.h>
#include <aap_protobuf/service/sensorsource/message/SensorType.pb.h>
#include <aap_protobuf/shared/MessageStatus.pb.h>

#include "screen_video.h"

extern "C" {
#include "acua_gotfix.h"
}

namespace {

std::atomic<bool> g_running(true);
std::atomic<bool> g_usbRunning(true);
volatile sig_atomic_t g_resumeRequested = 0;

void onSignal(int) {
  g_running.store(false);
}

void onResumeSignal(int) {
  g_resumeRequested = 1;
}

/* Single fprintf per line so concurrent strands cannot interleave. */
void logf(const char *fmt, ...) {
  static pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
  char buffer[1024];
  va_list ap;

  va_start(ap, fmt);
  vsnprintf(buffer, sizeof(buffer), fmt, ap);
  va_end(ap);

  pthread_mutex_lock(&mutex);
  fprintf(stderr, "[aa] %s\n", buffer);
  fflush(stderr);
  pthread_mutex_unlock(&mutex);
}

/* Per-frame/ping/touch diagnostics are noisy and cause an eMMC write every
 * line.  Keep lifecycle and error logging always on; verbose telemetry is
 * opt-in with AA_VERBOSE=1. */
bool verboseLogging() {
  static const bool enabled = getenv("AA_VERBOSE") != nullptr;
  return enabled;
}

void vlogf(const char *fmt, ...) {
  if (!verboseLogging()) {
    return;
  }
  static pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
  char buffer[1024];
  va_list ap;

  va_start(ap, fmt);
  vsnprintf(buffer, sizeof(buffer), fmt, ap);
  va_end(ap);

  pthread_mutex_lock(&mutex);
  fprintf(stderr, "[aa] %s\n", buffer);
  fflush(stderr);
  pthread_mutex_unlock(&mutex);
}

/* Target panel: 800x480 WVGA, capacitive touch. */
constexpr int kDisplayWidth = 800;
constexpr int kDisplayHeight = 480;
constexpr int kDensity = 160;

/*
 * Per-connection disconnect latch.  Both the libusb hotplug thread and the
 * asio control channel can report that the phone went away; the main thread
 * waits on this and tears the session down exactly once.
 */
struct ConnectionState {
  std::mutex mutex;
  std::condition_variable cv;
  bool disconnected = false;
  std::string reason;

  /* Projection UI requests from the phone (video focus native/projected). */
  bool haveProjectionState = false;
  bool projectionActive = false;
  std::string projectionReason;
  uint64_t projectionRevision = 0;

  void notifyDisconnected(const char *why) {
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (!disconnected) {
        reason = why != nullptr ? why : "";
      }
      disconnected = true;
    }
    cv.notify_all();
  }

  void notifyProjection(bool active, const char *why) {
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (haveProjectionState && projectionActive == active) {
        return;
      }
      haveProjectionState = true;
      projectionActive = active;
      projectionReason = why != nullptr ? why : "";
      ++projectionRevision;
    }
    cv.notify_all();
  }
};

}  // namespace

/*
 * Video sink channel (ChannelId::MEDIA_SINK_VIDEO).
 *
 * Owns the VideoMediaSinkService and implements its event handler.  Every
 * handler re-arms receive() before returning: aasdk's messageHandler only
 * re-arms on unhandled message ids.
 *
 * Frames are appended to /map/video.h264 (Annex-B, SPS/PPS first) so the
 * stream can be decoded on the host while the display pipeline is built.
 */
class VideoSink
    : public aasdk::channel::mediasink::video::IVideoMediaSinkServiceEventHandler,
      public std::enable_shared_from_this<VideoSink> {
 public:
  VideoSink(boost::asio::io_service::strand &strand,
            aasdk::messenger::IMessenger::Pointer messenger,
            std::shared_ptr<ConnectionState> connection)
      : strand_(strand),
        frames_(0),
        sessionId_(0),
        file_(nullptr),
        capture_(getenv("AA_CAPTURE") != nullptr),
        videoStarted_(false),
        videoVisible_(false),
        focusProjected_(true),
        stopped_(false),
        connection_(std::move(connection)) {
    service_ = std::make_shared<
        aasdk::channel::mediasink::video::VideoMediaSinkService>(
        strand_, messenger, aasdk::messenger::ChannelId::MEDIA_SINK_VIDEO);
  }

  void start() {
    service_->receive(shared_from_this());
  }

  /* Destroy the AA Screen window (revealing the stock UI) and decoder.
   * Called on the asio thread during session teardown. */
  void stop() {
    stopped_ = true;
    focusProjected_ = false;
    closeFile();
    video_.shutdown();
    videoStarted_ = false;
    videoVisible_ = false;
  }

  /* Head-unit-initiated re-entry after the phone moved focus to native UI.
   * An unsolicited VIDEO_FOCUS_PROJECTED indication asks the phone to send
   * projected focus and restart video without reconnecting USB. */
  void requestProjectedFocus() {
    if (stopped_) {
      return;
    }
    logf("video: requesting projected focus from phone");
    sendProjectedFocus();
  }

  /* Head-unit-initiated exit to the stock UI (physical HOME press while
   * projecting).  Hide immediately and stop accepting video, then send an
   * unsolicited native-focus indication so the phone follows.  The USB and
   * control session stay alive for a later projected-focus request. */
  void requestNativeFocus() {
    if (stopped_) {
      return;
    }
    logf("video: requesting native focus from phone");
    focusProjected_ = false;
    hideVideo("head-unit native focus");
    notifyProjection(false, "head-unit native focus");
    sendNativeFocus();
  }

  /*
   * The decoder and the Screen window are created on the first frame so
   * that a failed display init never blocks the protocol handshake, and
   * so the window only exists while a projection is actually running.
   */
  void ensureVideo() {
    if (videoStarted_ || stopped_) {
      return;
    }
    videoStarted_ = true;
    if (!video_.init(kDisplayWidth, kDisplayHeight)) {
      videoVisible_ = false;
      logf("video: display init failed; frames will be dropped");
    } else {
      videoVisible_ = true;
    }
  }

  void onChannelOpenRequest(
      const aap_protobuf::service::control::message::ChannelOpenRequest
          &request) override {
    logf("video: open request priority %d service %d",
         (int)request.priority(), (int)request.service_id());

    aap_protobuf::service::control::message::ChannelOpenResponse response;
    response.set_status(aap_protobuf::shared::MessageStatus::STATUS_SUCCESS);

    auto promise = aasdk::channel::SendPromise::defer(strand_);
    promise->then([]() { logf("video: open response sent"); },
                  [](const aasdk::error::Error &e) {
                    logf("video: open response failed: %s", e.what());
                  });
    service_->sendChannelOpenResponse(response, std::move(promise));

    service_->receive(shared_from_this());
  }

  void onMediaChannelSetupRequest(
      const aap_protobuf::service::media::shared::message::Setup &request)
      override {
    logf("video: setup request codec %d", (int)request.type());

    aap_protobuf::service::media::shared::message::Config response;
    response.set_status(
        aap_protobuf::service::media::shared::message::Config::STATUS_READY);
    /*
     * The DHU grants two credits on the video channel (Config
     * max_unacked: 2) and then replenishes one credit per message with
     * `ack: 1`.  Two credits of slack matter: with a single credit a
     * late ack stalls the phone's encoder permanently.  Keeping the
     * window at 2 also bounds queued video to ~66 ms at 30 fps, so a
     * transient render stall cannot build up seconds of stale frames.
     */
    response.set_max_unacked(2);
    response.add_configuration_indices(0);

    auto promise = aasdk::channel::SendPromise::defer(strand_);
    promise->then(
        [this, self = shared_from_this()]() {
          logf("video: setup response sent (READY)");
          /*
           * The DHU announces projected focus immediately after the
           * Config response, before the phone sends Start (reference
           * capture: Config then VideoFocusNotification, both on the
           * video channel).  Doing it here means the phone never has to
           * ask us for focus, and we do not have to send a second,
           * unsolicited focus change once the stream is running.
           */
          sendProjectedFocus();
        },
        [](const aasdk::error::Error &e) {
          logf("video: setup response failed: %s", e.what());
        });
    service_->sendChannelSetupResponse(response, std::move(promise));

    service_->receive(shared_from_this());
  }

  void sendProjectedFocus() {
    aap_protobuf::service::media::video::message::VideoFocusNotification focus;
    focus.set_focus(
        aap_protobuf::service::media::video::message::VIDEO_FOCUS_PROJECTED);
    focus.set_unsolicited(true);

    auto promise = aasdk::channel::SendPromise::defer(strand_);
    promise->then([]() { logf("video: focus notification sent (projected)"); },
                  [](const aasdk::error::Error &e) {
                    logf("video: focus notification failed: %s", e.what());
                  });
    service_->sendVideoFocusIndication(focus, std::move(promise));
  }

  void sendNativeFocus() {
    aap_protobuf::service::media::video::message::VideoFocusNotification focus;
    focus.set_focus(
        aap_protobuf::service::media::video::message::VIDEO_FOCUS_NATIVE);
    focus.set_unsolicited(true);

    auto promise = aasdk::channel::SendPromise::defer(strand_);
    promise->then([]() { logf("video: focus notification sent (native)"); },
                  [](const aasdk::error::Error &e) {
                    logf("video: focus notification failed: %s", e.what());
                  });
    service_->sendVideoFocusIndication(focus, std::move(promise));
  }

  void onMediaChannelStartIndication(
      const aap_protobuf::service::media::shared::message::Start &indication)
      override {
    sessionId_ = indication.session_id();
    logf("video: start session %d configuration %u", (int)sessionId_,
         (unsigned)indication.configuration_index());

    /*
     * A phone that accepted an unsolicited projected-focus request may
     * jump straight to Start without another focus request.  Treat Start
     * as projection active so touch is re-attached on re-entry.
     */
    focusProjected_ = true;
    showVideo("video start");
    notifyProjection(true, "video start");

    /*
     * Focus was already announced right after the Config response, so
     * there is nothing to send here: the DHU does not emit a second
     * focus notification when the phone starts the stream either.
     */
    service_->receive(shared_from_this());
  }

  void onMediaChannelStopIndication(
      const aap_protobuf::service::media::shared::message::Stop &) override {
    logf("video: stop indication after %d frames", frames_);
    focusProjected_ = false;
    teardownVideo("video stop");
    notifyProjection(false, "video stop");
    service_->receive(shared_from_this());
  }

  void onMediaWithTimestampIndication(
      aasdk::messenger::Timestamp::ValueType timestamp,
      const aasdk::common::DataConstBuffer &buffer) override {
    if (stopped_) {
      return;
    }
    if (!focusProjected_) {
      sendAck();
      service_->receive(shared_from_this());
      return;
    }
    ++frames_;

    if (frames_ <= 60 || frames_ % 100 == 0) {
      vlogf("video: frame %d ts %llu size %zu", frames_,
            (unsigned long long)timestamp, buffer.size);
    }

    writeFrame(buffer);

    ensureVideo();
    if (!videoVisible_) {
      showVideo("video frame");
      notifyProjection(true, "video frame");
    }
    if (buffer.size > 0) {
      video_.feed(buffer.cdata, buffer.size);
    }

    sendAck();
    service_->receive(shared_from_this());
  }

  /* MEDIA_MESSAGE_CODEC_CONFIG: SPS/PPS ahead of the first frame. */
  void onMediaIndication(const aasdk::common::DataConstBuffer &buffer)
      override {
    if (stopped_) {
      return;
    }
    logf("video: codec config %zu bytes", buffer.size);
    if (!focusProjected_) {
      sendAck();
      service_->receive(shared_from_this());
      return;
    }
    notifyProjection(true, "video config");
    writeFrame(buffer);

    ensureVideo();
    if (!videoVisible_) {
      showVideo("video config");
      notifyProjection(true, "video config");
    }
    if (buffer.size > 0) {
      video_.feed(buffer.cdata, buffer.size);
    }

    /*
     * The codec config consumes the single unacked credit, so the phone
     * will not send frame 1 until we ack it.  The DHU acks here too.
     */
    sendAck();
    service_->receive(shared_from_this());
  }

  void onVideoFocusRequest(
      const aap_protobuf::service::media::video::message::
          VideoFocusRequestNotification &request) override {
    const int mode = (int)request.mode();
    logf("video: focus request mode %d reason %d", mode,
         (int)request.reason());

    aap_protobuf::service::media::video::message::VideoFocusNotification focus;
    focus.set_focus(request.mode());
    focus.set_unsolicited(false);

    auto promise = aasdk::channel::SendPromise::defer(strand_);
    promise->then([]() { logf("video: focus response sent"); },
                  [](const aasdk::error::Error &e) {
                    logf("video: focus response failed: %s", e.what());
                  });
    service_->sendVideoFocusIndication(focus, std::move(promise));

    if (mode ==
            aap_protobuf::service::media::video::message::
                VIDEO_FOCUS_PROJECTED ||
        mode ==
            aap_protobuf::service::media::video::message::
                VIDEO_FOCUS_PROJECTED_NO_INPUT_FOCUS) {
      focusProjected_ = true;
      showVideo("video focus projected");
      notifyProjection(true, "video focus projected");
    } else if (mode ==
                   aap_protobuf::service::media::video::message::
                       VIDEO_FOCUS_NATIVE ||
               mode ==
                   aap_protobuf::service::media::video::message::
                       VIDEO_FOCUS_NATIVE_TRANSIENT) {
      focusProjected_ = false;
      hideVideo("video focus native");
      notifyProjection(false, "video focus native");
    }

    service_->receive(shared_from_this());
  }

  void onChannelError(const aasdk::error::Error &e) override {
    logf("video: channel error: %s", e.what());
    focusProjected_ = false;
    teardownVideo("video channel error");
    notifyProjection(false, "video channel error");
  }

 private:
  void notifyProjection(bool active, const char *why) {
    if (connection_) {
      connection_->notifyProjection(active, why);
    }
  }

  void showVideo(const char *why) {
    if (videoStarted_ && video_.ready() && !videoVisible_) {
      logf("video: showing projection window (%s)", why);
      if (video_.setVisible(true)) {
        videoVisible_ = true;
      }
    }
  }

  void hideVideo(const char *why) {
    if (videoStarted_ && video_.ready() && videoVisible_) {
      logf("video: hiding projection window (%s)", why);
      if (video_.setVisible(false)) {
        videoVisible_ = false;
      }
    }
  }

  void teardownVideo(const char *why) {
    closeFile();
    if (videoStarted_ || video_.ready()) {
      logf("video: resetting projection pipeline (%s)", why);
      video_.shutdown();
    }
    videoStarted_ = false;
    videoVisible_ = false;
  }
  /*
   * `Ack.ack` is a credit count, not a frame counter: with
   * max_unacked = 1 the head unit grants one credit per message and the
   * DHU sends exactly `ack: 1` every time (1881/1881 in the capture).
   */
  void sendAck() {
    aap_protobuf::service::media::source::message::Ack ack;
    ack.set_session_id(sessionId_);
    ack.set_ack(1);

    auto promise = aasdk::channel::SendPromise::defer(strand_);
    promise->then([]() {},
                  [](const aasdk::error::Error &e) {
                    logf("video: ack failed: %s", e.what());
                  });
    service_->sendMediaAckIndication(ack, std::move(promise));
  }

  void writeFrame(const aasdk::common::DataConstBuffer &buffer) {
    if (!capture_) {
      return;
    }
    if (file_ == nullptr) {
      file_ = fopen("/map/video.h264", "wb");
      if (file_ == nullptr) {
        logf("video: cannot open /map/video.h264 for writing");
        return;
      }
      logf("video: capturing stream to /map/video.h264");
    }

    if (buffer.size > 0) {
      fwrite(buffer.cdata, 1, buffer.size, file_);
    }

    if (frames_ % 30 == 0) {
      fflush(file_);
    }
  }

  void closeFile() {
    if (file_ != nullptr) {
      fclose(file_);
      file_ = nullptr;
      logf("video: stream closed after %d frames", frames_);
    }
  }

  boost::asio::io_service::strand &strand_;
  aasdk::channel::mediasink::video::IVideoMediaSinkService::Pointer service_;
  int frames_;
  int32_t sessionId_;
  FILE *file_;
  bool capture_;
  bool videoStarted_;
  bool videoVisible_;
  bool focusProjected_;
  bool stopped_;
  std::shared_ptr<ConnectionState> connection_;
  aa::ScreenVideo video_;
};

/*
 * Input source channel (ChannelId::INPUT_SOURCE).
 *
 * Answers the channel open and key binding requests.  Touch injection is
 * added once the display pipeline exists.
 */
class InputSource
    : public aasdk::channel::inputsource::IInputSourceServiceEventHandler,
      public std::enable_shared_from_this<InputSource> {
 public:
  InputSource(boost::asio::io_service::strand &strand,
              aasdk::messenger::IMessenger::Pointer messenger)
      : strand_(strand) {
    service_ = std::make_shared<aasdk::channel::inputsource::InputSourceService>(
        strand_, messenger);
  }

  void start() {
    service_->receive(shared_from_this());
  }

  void onChannelOpenRequest(
      const aap_protobuf::service::control::message::ChannelOpenRequest
          &request) override {
    logf("input: open request priority %d service %d", (int)request.priority(),
         (int)request.service_id());

    aap_protobuf::service::control::message::ChannelOpenResponse response;
    response.set_status(aap_protobuf::shared::MessageStatus::STATUS_SUCCESS);

    auto promise = aasdk::channel::SendPromise::defer(strand_);
    promise->then([]() { logf("input: open response sent"); },
                  [](const aasdk::error::Error &e) {
                    logf("input: open response failed: %s", e.what());
                  });
    service_->sendChannelOpenResponse(response, std::move(promise));

    service_->receive(shared_from_this());
  }

  void onKeyBindingRequest(
      const aap_protobuf::service::media::sink::message::KeyBindingRequest
          &request) override {
    logf("input: key binding request with %d keycodes",
         request.keycodes_size());

    aap_protobuf::service::media::sink::message::KeyBindingResponse response;
    response.set_status(aap_protobuf::shared::MessageStatus::STATUS_SUCCESS);

    auto promise = aasdk::channel::SendPromise::defer(strand_);
    promise->then([]() { logf("input: key binding response sent"); },
                  [](const aasdk::error::Error &e) {
                    logf("input: key binding response failed: %s", e.what());
                  });
    service_->sendKeyBindingResponse(response, std::move(promise));

    service_->receive(shared_from_this());
  }

  void onChannelError(const aasdk::error::Error &e) override {
    logf("input: channel error: %s", e.what());
  }

  /*
   * Inject one touch point into the projection.
   *
   * Coordinates are in the 800x480 video space the SDP advertises, and
   * action is a PointerAction value: 0 down, 1 up, 2 move.  The phone
   * treats a down/up pair as a tap, so a click is two reports.
   *
   * Must be called on the input strand; the caller (TouchCommandFile) already
   * runs there.
   */
  void sendTouch(int x, int y, int action) {
    if (x < 0) x = 0;
    if (y < 0) y = 0;
    if (x >= kDisplayWidth) x = kDisplayWidth - 1;
    if (y >= kDisplayHeight) y = kDisplayHeight - 1;

    aap_protobuf::service::inputsource::message::InputReport report;
    report.set_timestamp(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());

    auto *touch = report.mutable_touch_event();
    auto *pointer = touch->add_pointer_data();
    pointer->set_x(static_cast<uint32_t>(x));
    pointer->set_y(static_cast<uint32_t>(y));
    pointer->set_pointer_id(0);
    touch->set_action_index(0);
    touch->set_action(
        static_cast<aap_protobuf::service::inputsource::message::PointerAction>(
            action));

    ++touchReports_;
    if (action != 2 || touchReports_ <= 3 ||
        (touchReports_ % 50) == 0) {
      vlogf("input: touch (%d,%d) action %d", x, y, action);
    }

    auto promise = aasdk::channel::SendPromise::defer(strand_);
    promise->then([]() {},
                  [](const aasdk::error::Error &e) {
                    logf("input: touch report failed: %s", e.what());
                  });
    service_->sendInputReport(report, std::move(promise));
  }

 private:
  boost::asio::io_service::strand &strand_;
  aasdk::channel::inputsource::IInputSourceService::Pointer service_;
  unsigned long long touchReports_ = 0;
};

/*
 * Touch injection from a command file.
 *
 * The 13.5CY panel is an Atmel mXT540E on /dev/i2c4, polled by
 * vehicle.exe and republished through the ACUA Switch Manager IPC.
 * That listener is not wired up yet, so for now touches are injected by
 * appending lines to /map/touch.cmd:
 *
 *   echo "400 240 down" >> /map/touch.cmd
 *   echo "400 240 up"   >> /map/touch.cmd
 *
 * x and y are in the 800x480 projection space.  The file is read with a
 * tracked offset and never truncated, so appends from a shell are
 * race-free.  This drives the exact InputReport path the panel will
 * use, so the AA side can be validated against the phone before the
 * panel listener exists.
 */
class TouchCommandFile : public std::enable_shared_from_this<TouchCommandFile> {
 public:
  TouchCommandFile(boost::asio::io_service::strand &strand,
            boost::asio::io_service &ioService,
            std::shared_ptr<InputSource> input)
      : strand_(strand), timer_(ioService), input_(std::move(input)) {}

  void start() {
    const char *path = "/map/touch.cmd";

    fd_ = ::open(path, O_RDONLY | O_CREAT, 0666);
    if (fd_ < 0) {
      logf("touch: open(%s) failed: errno %d", path, errno);
      return;
    }

    /* Skip anything left over from a previous run. */
    offset_ = ::lseek(fd_, 0, SEEK_END);
    if (offset_ < 0) {
      offset_ = 0;
    }

    logf("touch: listening on %s at offset %ld", path, (long)offset_);
    schedulePoll();
  }

  void stop() {
    timer_.cancel();
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

 private:
  void schedulePoll() {
    timer_.expires_from_now(boost::posix_time::milliseconds(50));
    timer_.async_wait(strand_.wrap(
        [self = shared_from_this()](const boost::system::error_code &ec) {
          if (ec) {
            return;
          }
          self->poll();
          self->schedulePoll();
        }));
  }

  void poll() {
    off_t end = ::lseek(fd_, 0, SEEK_END);
    if (end < 0) {
      return;
    }

    /* A shell redirect that truncates the file resets our position. */
    if (end < offset_) {
      offset_ = 0;
    }
    if (end == offset_) {
      return;
    }

    ::lseek(fd_, offset_, SEEK_SET);

    char buf[256];
    for (;;) {
      ssize_t n = ::read(fd_, buf, sizeof(buf));
      if (n <= 0) {
        break;
      }
      offset_ += n;
      for (ssize_t i = 0; i < n; ++i) {
        if (buf[i] == '\n' || buf[i] == '\r') {
          if (!line_.empty()) {
            handleLine();
            line_.clear();
          }
        } else if (line_.size() < 64) {
          line_.push_back(buf[i]);
        }
      }
    }
  }

  void handleLine() {
    int x = 0, y = 0;
    char action[16] = {0};
    if (std::sscanf(line_.c_str(), "%d %d %15s", &x, &y, action) != 3) {
      logf("touch: bad command '%s'", line_.c_str());
      return;
    }

    int code;
    if (std::strcmp(action, "down") == 0) {
      code = 0;
    } else if (std::strcmp(action, "up") == 0) {
      code = 1;
    } else if (std::strcmp(action, "move") == 0) {
      code = 2;
    } else {
      logf("touch: unknown action '%s'", action);
      return;
    }

    input_->sendTouch(x, y, code);
  }

  boost::asio::io_service::strand &strand_;
  boost::asio::deadline_timer timer_;
  std::shared_ptr<InputSource> input_;
  int fd_ = -1;
  off_t offset_ = 0;
  std::string line_;
};

/*
 * Panel touch input through the ACUA Switch Manager IPC bus.
 *
 * The 13.5CY panel is an Atmel mXT540E that vehicle.exe polls over I2C
 * and republishes as a 0x210 message on group 0x80000040.  We subscribe
 * to that broadcast on a dedicated pthread (registration and _sys_RcvMsg
 * are thread-bound) and post decoded touches to the input strand.
 *
 * libacua.so has no section headers and its PLT is left unresolved when
 * dlopen()ed on QNX 6.5, so acua_gotfix_apply() repairs the GOT first.
 *
 * By default the native touch listeners (kingdom.exe, naviproxy.exe) are
 * snapshotted to /tmp/touch_regs.bak and unregistered while aa-app runs,
 * so touches do not also drive the stock UI.  They are restored on every
 * clean exit path.  Set AA_TOUCH_NO_TAKEOVER=1 to leave them alone.
 */
namespace {

constexpr unsigned kAcuaCmdTouch = 0x80000040u;
constexpr unsigned kAcuaCmdKey = 0x80000041u;
constexpr unsigned short kAcuaMsgTouch = 0x210;
constexpr unsigned short kAcuaRcvSize = 0x410;
constexpr unsigned short kAcuaPno = 0x7f03;
constexpr unsigned kAcuaRegCount = 0x14a7a4u;
constexpr unsigned kAcuaRegBase = 0x14a7a8u;
constexpr int kAcuaRegStride = 0x18;
constexpr int kAcuaRegMax = 30;
constexpr unsigned kAcuaOffGetPno = 0x6a584u;
constexpr const char *kAcuaSnapPath = "/tmp/touch_regs.bak";

struct AcuaRegEntry {
  unsigned group;
  unsigned short pno;
  unsigned short interval;
  unsigned short hres;
  unsigned short vres;
  unsigned char flag;
  unsigned char op;
  unsigned char dispatch;
  unsigned char removed;
};

sigjmp_buf g_acuaJmp;
std::mutex g_acuaBootstrapMutex;
volatile sig_atomic_t g_acuaGuard = 0;
volatile sig_atomic_t g_acuaGuardThread = 0;
volatile sig_atomic_t g_acuaFaulted = 0;

/* Separate fault guard for the persistent physical-key listener thread. */
sigjmp_buf g_keyAcuaJmp;
volatile sig_atomic_t g_keyAcuaGuard = 0;
volatile sig_atomic_t g_keyAcuaGuardThread = 0;

void acuaWakeHandler(int) {}

void acuaFaultHandler(int sig, siginfo_t *, void *) {
  const int self = (int)pthread_self();

  if (g_keyAcuaGuard && self == (int)g_keyAcuaGuardThread) {
    g_keyAcuaGuard = 0;
    siglongjmp(g_keyAcuaJmp, 1);
  }
  if (!g_acuaGuard || self != (int)g_acuaGuardThread) {
    struct sigaction dfl;
    memset(&dfl, 0, sizeof(dfl));
    dfl.sa_handler = SIG_DFL;
    sigemptyset(&dfl.sa_mask);
    sigaction(sig, &dfl, nullptr);
    raise(sig);
    return;
  }
  g_acuaFaulted = 1;
  siglongjmp(g_acuaJmp, 1);
}

/* vehicle.exe listener-table helpers shared by the touch and key threads.
 * The table lives in vehicle.exe's address space; /proc/<pid>/as gives us
 * read-only access without touching its ACUA transport. */
int acuaAsOpen(int pid) {
  char path[64];
  snprintf(path, sizeof(path), "/proc/%d/as", pid);
  return open(path, O_RDONLY);
}

bool acuaAsRead(int fd, unsigned addr, void *buf, int len) {
  unsigned char *p = static_cast<unsigned char *>(buf);
  int got = 0;
  if (lseek(fd, (off_t)addr, SEEK_SET) == (off_t)-1) {
    return false;
  }
  while (got < len) {
    int n = (int)read(fd, p + got, (size_t)(len - got));
    if (n <= 0) {
      return false;
    }
    got += n;
  }
  return true;
}

int acuaReadRegs(int pid, AcuaRegEntry *out, int max) {
  unsigned char b[kAcuaRegMax * kAcuaRegStride];
  unsigned char c[4];
  unsigned cnt;
  int fd, i, n;

  fd = acuaAsOpen(pid);
  if (fd < 0) {
    return -1;
  }
  if (!acuaAsRead(fd, kAcuaRegCount, c, 4)) {
    close(fd);
    return -1;
  }
  memcpy(&cnt, c, 4);
  if (cnt > (unsigned)kAcuaRegMax) {
    cnt = (unsigned)kAcuaRegMax;
  }
  if (cnt > (unsigned)max) {
    cnt = (unsigned)max;
  }
  n = (int)cnt * kAcuaRegStride;
  if (n && !acuaAsRead(fd, kAcuaRegBase, b, n)) {
    close(fd);
    return -1;
  }
  close(fd);

  for (i = 0; i < (int)cnt; ++i) {
    const unsigned char *p = b + i * kAcuaRegStride;
    memcpy(&out[i].group, p, 4);
    memcpy(&out[i].pno, p + 4, 2);
    out[i].flag = p[6];
    out[i].op = p[7];
    memcpy(&out[i].interval, p + 8, 2);
    memcpy(&out[i].hres, p + 10, 2);
    memcpy(&out[i].vres, p + 12, 2);
    out[i].dispatch = p[0x10];
    out[i].removed = 0;
  }
  return (int)cnt;
}

bool acuaPidLooksLikeVehicle(int pid) {
  AcuaRegEntry e[kAcuaRegMax];
  int n = acuaReadRegs(pid, e, kAcuaRegMax);
  if (n <= 0) {
    return false;
  }
  if (e[0].group != kAcuaCmdTouch && e[0].group != kAcuaCmdKey &&
      e[0].group != 0x80000042u) {
    return false;
  }
  return e[0].pno != 0;
}

int acuaFindVehiclePid() {
  FILE *f = popen("pidin ar 2>/dev/null", "r");
  int pid = 0;
  if (f) {
    char line[256];
    while (fgets(line, sizeof(line), f)) {
      if (strstr(line, "vehicle.exe")) {
        pid = atoi(line);
        break;
      }
    }
    pclose(f);
  }
  if (pid > 0) {
    return pid;
  }

  DIR *d = opendir("/proc");
  if (d) {
    struct dirent *de;
    while ((de = readdir(d)) != nullptr) {
      int p = atoi(de->d_name);
      if (p <= 0) {
        continue;
      }
      if (acuaPidLooksLikeVehicle(p)) {
        pid = p;
        break;
      }
    }
    closedir(d);
  }
  return pid;
}

bool acuaKeyEntryPresent(int pid, unsigned short pno) {
  AcuaRegEntry e[kAcuaRegMax];
  int n = acuaReadRegs(pid, e, kAcuaRegMax);
  for (int i = 0; i < n; ++i) {
    if (e[i].group == kAcuaCmdKey && e[i].pno == pno) {
      return true;
    }
  }
  return false;
}

}  // namespace

class AcuaTouchSource
    : public std::enable_shared_from_this<AcuaTouchSource> {
 public:
  typedef int (*fn_setup)(void);
  typedef unsigned short (*fn_getpno)(void);
  typedef int (*fn_setinfo)(unsigned short, unsigned, unsigned, unsigned);
  typedef int (*fn_reg)(unsigned short, unsigned, unsigned short,
                        unsigned short);
  typedef void (*fn_unreg)(unsigned short);
  typedef int (*fn_delivery)(unsigned short, unsigned, unsigned char,
                             unsigned char, unsigned short, unsigned short,
                             unsigned short);
  typedef int (*fn_delivery_local)(unsigned short, unsigned, unsigned char,
                                   unsigned char);
  typedef int (*fn_rcv)(unsigned short, unsigned short, void *, int);
  typedef int (*fn_regnode)(unsigned, int, int);

  AcuaTouchSource() = default;

  ~AcuaTouchSource() { stop(); }

  /*
   * The ACUA listener thread is persistent for the process lifetime.
   * Attach/detach bracket each Android Auto session: detach unregisters our
   * pno and restores vehicle.exe's native touch listeners, then the same
   * thread (same ACUA pno, same libacua bootstrap) waits for the next phone.
   * This avoids re-running _sys_SetupMM21API/_sys_SetThreadInfo and keeps
   * native touch alive whenever no phone is projecting.
   */
  bool start() {
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (started_) {
        return true;
      }
    }

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_sigaction = acuaFaultHandler;
    sa.sa_flags = SA_SIGINFO;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGSEGV, &sa, nullptr);
    sigaction(SIGBUS, &sa, nullptr);

    struct sigaction wake;
    memset(&wake, 0, sizeof(wake));
    wake.sa_handler = acuaWakeHandler;
    wake.sa_flags = 0;  /* no SA_RESTART: must interrupt _sys_RcvMsg */
    sigemptyset(&wake.sa_mask);
    sigaction(SIGUSR1, &wake, nullptr);

    g_acuaFaulted = 0;
    quit_.store(false);
    detach_.store(false);
    done_.store(false);
    int rc = pthread_create(&thread_, nullptr, &AcuaTouchSource::threadMain,
                            this);
    if (rc != 0) {
      logf("touch: pthread_create failed: %d", rc);
      thread_ = 0;
      return false;
    }
    std::lock_guard<std::mutex> lock(mu_);
    started_ = true;
    return true;
  }

  /* Hand a new session's input sink to the listener thread. */
  void attach(boost::asio::io_service::strand &strand,
              std::shared_ptr<InputSource> input) {
    bool launch = false;
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (!started_ || failed_) {
        logf("touch: ACUA service unavailable; input not attached");
        return;
      }
      strand_ = &strand;
      input_ = std::move(input);
      detach_.store(false);
      wantAttach_ = true;
      launch = busy_;
    }
    logf("touch: arming ACUA listener for new session");
    cv_.notify_all();
    (void)launch;
  }

  /*
   * Stop listening, unregister 0x7f03 and restore the native listeners
   * before returning.  The ACUA thread stays alive for the next session.
   */
  void detach() {
    if (!started_) {
      return;
    }
    std::unique_lock<std::mutex> lock(mu_);
    wantAttach_ = false;
    detach_.store(true);
    cv_.notify_all();
    while (busy_) {
      lock.unlock();
      pthread_kill(thread_, SIGUSR1);
      usleep(5000);
      lock.lock();
      if (busy_) {
        cv_.wait_for(lock, std::chrono::milliseconds(20));
      }
    }
    input_.reset();
    strand_ = nullptr;
    detach_.store(false);
  }

  void stop() {
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (!started_) {
        return;
      }
      quit_.store(true);
      wantAttach_ = false;
      detach_.store(true);
    }
    cv_.notify_all();
    for (int i = 0; i < 1000 && !done_.load(); ++i) {
      pthread_kill(thread_, SIGUSR1);
      usleep(5000);
    }
    pthread_join(thread_, nullptr);
    thread_ = 0;
    started_ = false;
    logf("touch: ACUA listener stopped");
  }

 private:
  static void *threadMain(void *arg) {
    AcuaTouchSource *self = static_cast<AcuaTouchSource *>(arg);
    self->threadLoop();
    self->done_.store(true);
    return nullptr;
  }

  template <typename Fn>
  bool guarded(const char *what, Fn fn) {
    g_acuaGuardThread = (sig_atomic_t)pthread_self();
    g_acuaGuard = 1;
    if (sigsetjmp(g_acuaJmp, 1) != 0) {
      g_acuaGuard = 0;
      g_acuaFaulted = 1;
      logf("touch: fault in libacua during %s", what);
      return false;
    }
    fn();
    g_acuaGuard = 0;
    return true;
  }

  void threadLoop() {
    logf("touch: starting ACUA listener service");

    bool ok = guarded("bootstrap", [this]() { bootstrap(); });
    if (!ok || !ready_) {
      {
        std::lock_guard<std::mutex> lock(mu_);
        failed_ = true;
      }
      logf("touch: ACUA service unavailable; native touch left alone");
      cv_.notify_all();
      return;
    }
    drainStale();
    if (g_acuaFaulted) {
      std::lock_guard<std::mutex> lock(mu_);
      failed_ = true;
      cv_.notify_all();
      return;
    }

    for (;;) {
      {
        std::unique_lock<std::mutex> lock(mu_);
        cv_.wait(lock, [this]() {
          return quit_.load() || (wantAttach_ && !busy_);
        });
        if (quit_.load()) {
          break;
        }
        wantAttach_ = false;
        if (detach_.load() || input_ == nullptr || strand_ == nullptr) {
          continue;
        }
        busy_ = true;
      }
      runSession();
      {
        std::lock_guard<std::mutex> lock(mu_);
        busy_ = false;
      }
      cv_.notify_all();
    }
  }

  void runSession() {
    logf("touch: starting ACUA listener on pno 0x%04x", kAcuaPno);
    registered_ = false;
    haveSnap_ = false;
    snapCount_ = 0;
    vehiclePid_ = 0;
    down_ = false;
    lastX_ = lastY_ = -1;
    badMessages_ = 0;

    if (detach_.load()) {
      return;
    }

    drainStale();
    if (g_acuaFaulted) {
      cleanup(true);
      return;
    }

    takeoverNative();
    if (g_acuaFaulted) {
      cleanup(true);
      return;
    }
    if (detach_.load()) {
      cleanup(true);
      return;
    }

    int rc = -1;
    if (!guarded("register", [this, &rc]() {
          rc = reg_(kAcuaPno, 20, 800, 480);
        })) {
      cleanup(true);
      return;
    }
    logf("touch: register(0x%04x, 20, 800, 480) -> %d", kAcuaPno, rc);
    if (rc != 0) {
      if (rc == -5) {
        logf("touch: registration table full (-5); restoring native touch");
      } else if (rc == -4) {
        logf("touch: registration bad arguments (-4)");
      } else {
        logf("touch: registration failed with 0x%08x", (unsigned)rc);
      }
      cleanup(true);
      return;
    }
    registered_ = true;
    logf("touch: registered; listening for panel touches");

    unsigned char buf[kAcuaRcvSize];
    while (!detach_.load() && !quit_.load()) {
      int r = 0;
      if (!guarded("receive", [&]() {
            r = rcv_(kAcuaPno, kAcuaRcvSize, buf, 0);
          })) {
        break;
      }
      if (r == 1) {
        decode(buf);
      } else if (r != 4) {
        /* Interrupted, spurious empty, or unexpected status. */
        usleep(1000);
      }
    }

    if (g_acuaFaulted) {
      logf("touch: stopping after libacua fault");
    } else {
      logf("touch: stopping listener");
    }
    bool hadFault = g_acuaFaulted != 0;
    cleanup(true);
    if (hadFault || g_acuaFaulted) {
      logf("touch: exiting after libacua fault without teardown");
      _exit(9);
    }
  }

  void bootstrap() {
    std::lock_guard<std::mutex> libLock(g_acuaBootstrapMutex);
    if (!dlopen("/fs/sd0/libcpp.so.4", RTLD_NOW | RTLD_GLOBAL)) {
      logf("touch: libcpp preload failed: %s", dlerror());
    }
    H_ = dlopen("/fs/sd0/libacua.so", RTLD_NOW | RTLD_GLOBAL);
    if (!H_) {
      logf("touch: dlopen libacua failed: %s", dlerror());
      return;
    }

    base_ = (unsigned)dlsym(H_, "_sys_GetPno") - kAcuaOffGetPno;
    if (acua_gotfix_apply(H_, base_) < 0) {
      logf("touch: GOT repair failed (base 0x%08x)", base_);
      return;
    }

    setup_ = reinterpret_cast<fn_setup>(dlsym(H_, "_sys_SetupMM21API"));
    getpno_ = reinterpret_cast<fn_getpno>(dlsym(H_, "_sys_GetPno"));
    setinfo_ = reinterpret_cast<fn_setinfo>(dlsym(H_, "_sys_SetThreadInfo"));
    reg_ = reinterpret_cast<fn_reg>(
        dlsym(H_, "Sw_Manager_registerListener_Touch"));
    unreg_ = reinterpret_cast<fn_unreg>(
        dlsym(H_, "Sw_Manager_unregisterListener_Touch"));
    delivery_ = reinterpret_cast<fn_delivery>(
        dlsym(H_, "_Z24Sw_Manager_DeliveryEntrytjhhttt"));
    deliveryLocal_ = reinterpret_cast<fn_delivery_local>(
        dlsym(H_, "Sw_Manager_DeliveryEntry_Local"));
    rcv_ = reinterpret_cast<fn_rcv>(dlsym(H_, "_sys_RcvMsg"));
    regnode_ = reinterpret_cast<fn_regnode>(
        dlsym(H_, "ArtMsg_RegisterNode_mm21"));

    if (!setup_ || !getpno_ || !setinfo_ || !reg_ || !rcv_) {
      logf("touch: missing libacua symbols");
      return;
    }

    int r = setup_();
    logf("touch: SetupMM21API -> %d", r);
    r = setinfo_(kAcuaPno, (unsigned)getpid(),
                 (unsigned)pthread_self(), 0);
    logf("touch: SetThreadInfo -> %d", r);
    unsigned short pno = getpno_();
    logf("touch: GetPno -> 0x%04x (requested 0x%04x)", pno, kAcuaPno);
    if (pno != kAcuaPno) {
      logf("touch: _sys_GetPno did not accept 0x%04x; stopping", kAcuaPno);
      return;
    }
    pno_ = pno;

    if (regnode_) {
      r = regnode_(pno_, (int)getpid(), (int)pthread_self());
      logf("touch: ArtMsg_RegisterNode_mm21 -> %d", r);
    } else {
      logf("touch: ArtMsg_RegisterNode_mm21 unavailable");
    }

    ready_ = true;
  }

  void drainStale() {
    if (!delivery_) {
      return;
    }
    /* vehicle.exe's unregister path (FUN_00124570) only matches group
     * 0x80000040; non-touch groups cannot be removed through this API. */
    const unsigned short stale[] = {0x7f01, 0x0000, kAcuaPno};
    for (size_t k = 0; k < sizeof(stale) / sizeof(stale[0]); ++k) {
      unsigned short op = stale[k];
      int removed = 0;
      int r = 0;
      for (int it = 0; it < 40; ++it) {
        if (!guarded("drain", [&]() {
              r = delivery_(op, kAcuaCmdTouch, 2, 1, 0, 0, 0);
            })) {
          return;
        }
        if ((unsigned)r == 0xfffffffc) {
          break;
        }
        if (r == 0) {
          ++removed;
          continue;
        }
        break;
      }
      if (removed > 0) {
        logf("touch: drained %d stale entry(ies) for pno 0x%04x", removed,
             op);
      }
    }
  }

  void takeoverNative() {
    if (getenv("AA_TOUCH_NO_TAKEOVER") != nullptr) {
      logf("touch: native takeover disabled; passive listen only");
      return;
    }
    if (!delivery_) {
      logf("touch: DeliveryEntry unavailable; no takeover");
      return;
    }

    int pid = acuaFindVehiclePid();
    if (pid <= 0) {
      logf("touch: vehicle.exe not found; passive listen only");
      return;
    }

    int n = acuaReadRegs(pid, snap_, kAcuaRegMax);
    if (n <= 0) {
      logf("touch: cannot read listener table of pid %d", pid);
      return;
    }
    vehiclePid_ = pid;
    snapCount_ = n;
    haveSnap_ = true;

    logf("touch: takeover: vehicle.exe pid %d, %d listener entries", pid, n);
    if (snapWrite(pid, snap_, n) != 0) {
      logf("touch: WARNING cannot write %s", kAcuaSnapPath);
    } else {
      logf("touch: snapshot saved to %s", kAcuaSnapPath);
    }

    unsigned short done[kAcuaRegMax];
    int ndone = 0;
    for (int i = 0; i < n; ++i) {
      if (snap_[i].group != kAcuaCmdTouch || snap_[i].pno == kAcuaPno) {
        continue;
      }
      int j;
      for (j = 0; j < ndone; ++j) {
        if (done[j] == snap_[i].pno) {
          break;
        }
      }
      if (j < ndone) {
        continue;
      }
      done[ndone++] = snap_[i].pno;

      unsigned short op = snap_[i].pno;
      int r = -1;
      if (!guarded("takeover unregister", [&]() {
            r = delivery_(op, kAcuaCmdTouch, 2, 1, 0, 0, 0);
          })) {
        return;
      }
      logf("touch: takeover unregister 0x%04x -> %d", op, r);
      if (r == 0) {
        for (int k = 0; k < n; ++k) {
          if (snap_[k].pno == op && snap_[k].group == kAcuaCmdTouch) {
            snap_[k].removed = 1;
          }
        }
      }
    }

    AcuaRegEntry cur[kAcuaRegMax];
    int nc = acuaReadRegs(pid, cur, kAcuaRegMax);
    if (nc >= 0) {
      int left = 0;
      for (int i = 0; i < nc; ++i) {
        if (cur[i].group == kAcuaCmdTouch && cur[i].pno != kAcuaPno) {
          ++left;
        }
      }
      logf("touch: %d native touch listener(s) left", left);
    }
    logf("touch: native UI touch is OFF while phone projects");
  }

  void cleanup(bool restore) {
    if (registered_) {
      if (guarded("unregister", [this]() {
            if (unreg_) {
              unreg_(pno_);
            }
          })) {
        logf("touch: unregistered 0x%04x", pno_);
      }
      registered_ = false;
    }

    if (restore && haveSnap_ && delivery_ && vehiclePid_ > 0) {
      if (guarded("restore", [this]() { restoreEntries(); })) {
      }
    }
  }

  void decode(const unsigned char *buf) {
    unsigned short cmd = *(const unsigned short *)(buf + 0x08);
    unsigned short len = *(const unsigned short *)(buf + 0x0a);
    const unsigned char *p = buf + 0x10;

    if (cmd != kAcuaMsgTouch) {
      if (badMessages_ < 5) {
        logf("touch: unexpected ACUA cmd 0x%04x len 0x%04x", cmd, len);
      }
      ++badMessages_;
      return;
    }
    if (len < 0x10) {
      if (badMessages_ < 5) {
        logf("touch: short ACUA 0x210 len 0x%04x", len);
      }
      ++badMessages_;
      return;
    }

    int state = p[4];
    int x = p[8] | (p[9] << 8);
    int y = p[10] | (p[11] << 8);
    if (x >= kDisplayWidth) {
      x = kDisplayWidth - 1;
    }
    if (y >= kDisplayHeight) {
      y = kDisplayHeight - 1;
    }
    if (x < 0) {
      x = 0;
    }
    if (y < 0) {
      y = 0;
    }

    if (state == 2) {  /* press */
      down_ = true;
      lastX_ = x;
      lastY_ = y;
      postTouch(x, y, 0);
    } else if (state == 1) {  /* move */
      if (!down_) {
        down_ = true;
        lastX_ = x;
        lastY_ = y;
        postTouch(x, y, 0);
      } else if (x != lastX_ || y != lastY_) {
        lastX_ = x;
        lastY_ = y;
        postTouch(x, y, 2);
      }
    } else if (state == 4) {  /* release */
      if (down_) {
        down_ = false;
        lastX_ = x;
        lastY_ = y;
        postTouch(x, y, 1);
      }
    }
  }

  void postTouch(int x, int y, int action) {
    /* detach() waits for busy_ to clear before releasing input_/strand_. */
    auto input = input_;
    boost::asio::io_service::strand *strand = strand_;
    if (!input || strand == nullptr) {
      return;
    }
    strand->post([input, x, y, action]() {
      input->sendTouch(x, y, action);
    });
  }

  static int snapWrite(int pid, const AcuaRegEntry *e, int n) {
    FILE *f = fopen(kAcuaSnapPath, "w");
    if (!f) {
      return -1;
    }
    fprintf(f, "# touch_overlay listener snapshot, vehicle.exe pid %d\n", pid);
    fprintf(f, "# idx group      pno  interval hres vres flag op disp\n");
    for (int i = 0; i < n; ++i) {
      fprintf(f, "%d %08x %04x %u %u %u %u %u %u\n", i, e[i].group,
              e[i].pno, e[i].interval, e[i].hres, e[i].vres, e[i].flag,
              e[i].op, e[i].dispatch);
    }
    fclose(f);
    return 0;
  }

  void restoreEntries() {
    AcuaRegEntry cur[kAcuaRegMax];
    int nc = acuaReadRegs(vehiclePid_, cur, kAcuaRegMax);
    if (nc < 0) {
      logf("touch: restore cannot read listener table");
      return;
    }

    int ok = 0, skip = 0, bad = 0;
    for (int i = 0; i < snapCount_; ++i) {
      if (snap_[i].group != kAcuaCmdTouch || snap_[i].pno == kAcuaPno) {
        continue;
      }
      bool dup = false;
      for (int j = 0; j < nc; ++j) {
        if (cur[j].group == snap_[i].group && cur[j].pno == snap_[i].pno &&
            cur[j].interval == snap_[i].interval &&
            cur[j].hres == snap_[i].hres &&
            cur[j].vres == snap_[i].vres &&
            cur[j].dispatch == snap_[i].dispatch) {
          dup = true;
          break;
        }
      }
      if (dup) {
        ++skip;
        continue;
      }

      int r;
      if (snap_[i].dispatch) {
        if (!deliveryLocal_) {
          ++bad;
          logf("touch: restore 0x%04x local, DeliveryEntry_Local missing",
               snap_[i].pno);
          continue;
        }
        r = deliveryLocal_(snap_[i].pno, snap_[i].group, 1, snap_[i].flag);
      } else {
        r = delivery_(snap_[i].pno, snap_[i].group, 1, snap_[i].flag,
                      snap_[i].interval, snap_[i].hres, snap_[i].vres);
      }
      if (r == 0) {
        ++ok;
      } else {
        ++bad;
        logf("touch: restore 0x%04x group 0x%08x -> %d", snap_[i].pno,
             snap_[i].group, r);
      }
    }
    logf("touch: restore %d re-registered, %d already present, %d failed", ok,
         skip, bad);
  }

  std::mutex mu_;
  std::condition_variable cv_;
  bool wantAttach_ = false;
  bool busy_ = false;
  bool failed_ = false;
  boost::asio::io_service::strand *strand_ = nullptr;
  std::shared_ptr<InputSource> input_;
  pthread_t thread_ = 0;
  bool started_ = false;
  std::atomic<bool> quit_{false};
  std::atomic<bool> detach_{false};
  std::atomic<bool> done_{false};

  void *H_ = nullptr;
  unsigned base_ = 0;
  fn_setup setup_ = nullptr;
  fn_getpno getpno_ = nullptr;
  fn_setinfo setinfo_ = nullptr;
  fn_reg reg_ = nullptr;
  fn_unreg unreg_ = nullptr;
  fn_delivery delivery_ = nullptr;
  fn_delivery_local deliveryLocal_ = nullptr;
  fn_rcv rcv_ = nullptr;
  fn_regnode regnode_ = nullptr;
  unsigned short pno_ = 0;
  bool ready_ = false;
  bool registered_ = false;

  AcuaRegEntry snap_[kAcuaRegMax];
  int snapCount_ = 0;
  bool haveSnap_ = false;
  int vehiclePid_ = 0;

  bool down_ = false;
  int lastX_ = -1;
  int lastY_ = -1;
  int badMessages_ = 0;
};

/*
 * Physical faceplate key listener (ACUA group 0x80000041, cmd 0x0211).
 *
 * Key listening is additive: the stock UI keeps receiving the same button
 * events, so HOME both navigates the stock UI and lets aa-app switch its
 * own projection/window state.  Key entries cannot be unregistered, so
 * registration is idempotent and a previous run's entry is reused.
 *
 * Uses its own ACUA pno (0x7f02, the established safe key node) and its own
 * persistent thread because libacua binds pno/thread state per pthread.
 */
class AcuaKeySource {
 public:
  typedef int (*fn_setup)(void);
  typedef unsigned short (*fn_getpno)(void);
  typedef int (*fn_setinfo)(unsigned short, unsigned, unsigned, unsigned);
  typedef int (*fn_delivery)(unsigned short, unsigned, unsigned char,
                             unsigned char, unsigned short, unsigned short,
                             unsigned short);
  typedef int (*fn_rcv)(unsigned short, unsigned short, void *, int);
  typedef int (*fn_regnode)(unsigned, int, int);

  explicit AcuaKeySource(std::function<void()> onHomePress)
      : onHomePress_(std::move(onHomePress)) {}

  ~AcuaKeySource() { stop(); }

  bool start() {
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (started_) {
        return true;
      }
    }

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_sigaction = acuaFaultHandler;
    sa.sa_flags = SA_SIGINFO;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGSEGV, &sa, nullptr);
    sigaction(SIGBUS, &sa, nullptr);

    struct sigaction wake;
    memset(&wake, 0, sizeof(wake));
    wake.sa_handler = acuaWakeHandler;
    wake.sa_flags = 0;  /* no SA_RESTART: must interrupt _sys_RcvMsg */
    sigemptyset(&wake.sa_mask);
    sigaction(SIGUSR1, &wake, nullptr);

    quit_.store(false);
    done_.store(false);
    int rc = pthread_create(&thread_, nullptr, &AcuaKeySource::threadMain,
                            this);
    if (rc != 0) {
      logf("keys: pthread_create failed: %d", rc);
      thread_ = 0;
      return false;
    }
    {
      std::lock_guard<std::mutex> lock(mu_);
      started_ = true;
    }
    return true;
  }

  void stop() {
    if (!started_) {
      return;
    }
    quit_.store(true);
    for (int i = 0; i < 1000 && !done_.load(); ++i) {
      pthread_kill(thread_, SIGUSR1);
      usleep(5000);
    }
    pthread_join(thread_, nullptr);
    thread_ = 0;
    started_ = false;
    logf("keys: ACUA key listener stopped");
  }

 private:
  static constexpr unsigned short kPno = 0x7f02;
  static constexpr unsigned short kMsgKey = 0x211;
  static constexpr unsigned short kRcvSize = 0x410;
  static constexpr int kHomeBit = 35;

  static void *threadMain(void *arg) {
    AcuaKeySource *self = static_cast<AcuaKeySource *>(arg);
    self->threadLoop();
    self->done_.store(true);
    return nullptr;
  }

  template <typename Fn>
  bool guarded(const char *what, Fn fn) {
    g_keyAcuaGuardThread = (sig_atomic_t)pthread_self();
    g_keyAcuaGuard = 1;
    if (sigsetjmp(g_keyAcuaJmp, 1) != 0) {
      g_keyAcuaGuard = 0;
      logf("keys: fault in libacua during %s", what);
      return false;
    }
    fn();
    g_keyAcuaGuard = 0;
    return true;
  }

  void threadLoop() {
    logf("keys: starting ACUA key listener service on pno 0x%04x", kPno);
    if (!guarded("bootstrap", [this]() { bootstrap(); }) || !ready_) {
      logf("keys: ACUA key service unavailable; HOME key disabled");
      return;
    }
    if (quit_.load()) {
      return;
    }
    if (!registerKey()) {
      logf("keys: HOME key disabled");
      return;
    }

    unsigned char buf[kRcvSize];
    for (int k = 0; k < 256 && !quit_.load(); ++k) {
      int r = -1;
      if (!guarded("drain", [&]() {
            r = rcv_(pno_, kRcvSize, buf, 1);
          })) {
        return;
      }
      if (r != 1) {
        break;
      }
    }

    while (!quit_.load()) {
      int r = 0;
      if (!guarded("receive", [&]() {
            r = rcv_(pno_, kRcvSize, buf, 0);
          })) {
        break;
      }
      if (r == 1) {
        decode(buf);
      } else if (r != 4) {
        usleep(1000);
      }
    }
    logf("keys: listener stopped");
  }

  void bootstrap() {
    std::lock_guard<std::mutex> libLock(g_acuaBootstrapMutex);
    if (!dlopen("/fs/sd0/libcpp.so.4", RTLD_NOW | RTLD_GLOBAL)) {
      logf("keys: libcpp preload failed: %s", dlerror());
    }
    H_ = dlopen("/fs/sd0/libacua.so", RTLD_NOW | RTLD_GLOBAL);
    if (!H_) {
      logf("keys: dlopen libacua failed: %s", dlerror());
      return;
    }

    base_ = (unsigned)dlsym(H_, "_sys_GetPno") - kAcuaOffGetPno;
    if (acua_gotfix_apply(H_, base_) < 0) {
      logf("keys: GOT repair failed (base 0x%08x)", base_);
      return;
    }

    setup_ = reinterpret_cast<fn_setup>(dlsym(H_, "_sys_SetupMM21API"));
    getpno_ = reinterpret_cast<fn_getpno>(dlsym(H_, "_sys_GetPno"));
    setinfo_ = reinterpret_cast<fn_setinfo>(dlsym(H_, "_sys_SetThreadInfo"));
    delivery_ = reinterpret_cast<fn_delivery>(
        dlsym(H_, "_Z24Sw_Manager_DeliveryEntrytjhhttt"));
    rcv_ = reinterpret_cast<fn_rcv>(dlsym(H_, "_sys_RcvMsg"));
    regnode_ = reinterpret_cast<fn_regnode>(
        dlsym(H_, "ArtMsg_RegisterNode_mm21"));

    if (!setup_ || !getpno_ || !setinfo_ || !delivery_ || !rcv_) {
      logf("keys: missing libacua symbols");
      return;
    }

    int r = setup_();
    logf("keys: SetupMM21API -> %d", r);
    r = setinfo_(kPno, (unsigned)getpid(), (unsigned)pthread_self(), 0);
    logf("keys: SetThreadInfo -> %d", r);
    unsigned short pno = getpno_();
    logf("keys: GetPno -> 0x%04x (requested 0x%04x)", pno, kPno);
    if (pno != kPno) {
      logf("keys: _sys_GetPno did not accept 0x%04x; stopping", kPno);
      return;
    }
    pno_ = pno;

    if (regnode_) {
      r = regnode_(pno_, (int)getpid(), (int)pthread_self());
      logf("keys: ArtMsg_RegisterNode_mm21 -> %d", r);
    } else {
      logf("keys: ArtMsg_RegisterNode_mm21 unavailable");
    }
    ready_ = true;
  }

  bool registerKey() {
    int pid = acuaFindVehiclePid();
    if (pid <= 0) {
      logf("keys: cannot locate vehicle.exe");
      return false;
    }

    if (acuaKeyEntryPresent(pid, pno_)) {
      logf("keys: 0x%04x already on group 0x%08x; reusing", pno_,
           kAcuaCmdKey);
      return true;
    }

    int r = -1;
    if (!guarded("register", [&]() {
          r = delivery_(pno_, kAcuaCmdKey, 1, 1, 0, 0, 0);
        })) {
      return false;
    }
    logf("keys: register 0x%04x -> %d", pno_, r);
    if (r == 0) {
      return true;
    }
    if (r == -5) {
      logf("keys: listener table full (-5); not looping");
    } else if ((unsigned)r == 0xfffffffc) {
      logf("keys: bad arguments (-4)");
    } else {
      logf("keys: registration failed with 0x%08x", (unsigned)r);
    }
    return false;
  }

  void decode(const unsigned char *buf) {
    unsigned short cmd = 0;
    unsigned short len = 0;
    memcpy(&cmd, buf + 0x08, sizeof(cmd));
    memcpy(&len, buf + 0x0a, sizeof(len));
    if (cmd != kMsgKey) {
      if (bad_ < 5) {
        logf("keys: unexpected ACUA cmd 0x%04x len 0x%04x", cmd, len);
      }
      ++bad_;
      return;
    }
    if (len < 12) {
      if (bad_ < 5) {
        logf("keys: short 0x211 len 0x%04x", len);
      }
      ++bad_;
      return;
    }

    const unsigned char *p = buf + 0x10;
    unsigned long long mask = 0;
    for (int j = 0; j < 8; ++j) {
      mask |= static_cast<unsigned long long>(p[4 + j]) << (8 * j);
    }
    if (mask == 0) {
      return;  /* release */
    }
    if (mask & (1ULL << kHomeBit)) {
      logf("keys: HOME press");
      if (onHomePress_) {
        onHomePress_();
      }
    }
  }

  std::function<void()> onHomePress_;
  std::mutex mu_;
  pthread_t thread_ = 0;
  bool started_ = false;
  std::atomic<bool> quit_{false};
  std::atomic<bool> done_{false};

  void *H_ = nullptr;
  unsigned base_ = 0;
  fn_setup setup_ = nullptr;
  fn_getpno getpno_ = nullptr;
  fn_setinfo setinfo_ = nullptr;
  fn_delivery delivery_ = nullptr;
  fn_rcv rcv_ = nullptr;
  fn_regnode regnode_ = nullptr;
  unsigned short pno_ = 0;
  bool ready_ = false;
  int bad_ = 0;
};

/*
 * Sound.exe VoiceIn/ECNR microphone capture backend.
 *
 * The stock Sound service owns the mic ADC and the QNX Acoustics SSE
 * front end (CECNRFilter).  Its VoiceIn API (exported by /fs/sd0/libacua.so)
 * is the same path libVBTAudioStream/vrmanager use for the onboard voice
 * recogniser: the client registers 20 containers, Sound fills them with
 * processed 16 kHz mono S16LE PCM, and a small inner notification
 * (cmd 0xbe01, payload {list_id, buf_id}) tells us which container is
 * ready; the container is re-registered after we consume it.
 *
 * For the VoiceIn device (device id 2) Sound selects its ECNR writer filter
 * only when ECNR_EnableInfo_ShareMem says mode == 1.  libacua's
 * ECNR_Enable(1, 0) maps to the VoiceIn/VR ECNR configuration under
 * /fs/backup/sound/sse (AEC + mic analysis).  The HF (0/2) ECNR profiles
 * are the 8 kHz hands-free/VoiceTransfer path and are not used here.
 *
 * All libacua/VoiceIn calls run on one persistent worker thread because
 * libacua caches the ACUA pno per pthread and Sound's SoundAgent callback
 * thread forwards notifications to the pno supplied in VoiceIn_AddBuffer.
 * The worker bootstraps libacua with the same GOT-repair trick as touch.
 */
class SoundVoiceIn {
 public:
  using FrameCallback = std::function<void(const uint8_t *, size_t)>;

  SoundVoiceIn() = default;
  ~SoundVoiceIn();
  SoundVoiceIn(const SoundVoiceIn &) = delete;
  SoundVoiceIn &operator=(const SoundVoiceIn &) = delete;

  bool startCapture(FrameCallback callback);
  void stopCapture();
  void shutdown();

 private:
  static constexpr unsigned short kPno = 0x7f10;
  static constexpr unsigned kOffGetPno = 0x6a584u;
  static constexpr size_t kRingBytes = 0x410;
  static constexpr size_t kBufBytes = 640;  /* 20 ms at 16 kHz mono s16 */
  static constexpr int kBufCount = 20;      /* same count as libVBTAudioStream */
  static constexpr unsigned kRate = 16000;
  /* VoiceIn_AddBuffer format word: high16=bits, low16=channels. */
  static constexpr unsigned kFmtPacked = (16u << 16) | 1u;

  struct VinDesc {
    unsigned int type;      /* 0 = create input list, 1 = add buffer */
    unsigned int reserved;  /* must be 0 */
    void *buffer;
    unsigned int size;
  };

  typedef int (*fn_setup)(void);
  typedef unsigned short (*fn_getpno)(void);
  typedef int (*fn_setinfo)(unsigned short, unsigned, unsigned, unsigned);
  typedef int (*fn_regnode)(unsigned, int, int);
  typedef int (*fn_rcv)(unsigned short, unsigned short, void *, int);
  typedef int (*fn_vin_getdev)(unsigned, unsigned *);
  typedef int (*fn_vin_add)(unsigned, VinDesc *, unsigned short *,
                            unsigned short *, unsigned, unsigned, unsigned,
                            unsigned, unsigned);
  typedef int (*fn_vin_start)(unsigned, unsigned, unsigned, unsigned,
                              unsigned);
  typedef int (*fn_vin_stop)(unsigned, unsigned, unsigned, unsigned);
  typedef int (*fn_ecnr_issup)(unsigned *);
  typedef int (*fn_ecnr_isen)(unsigned *, unsigned *);
  typedef int (*fn_ecnr_enable)(int, int);
  typedef int (*fn_ecnr_disable)(void);

  bool ensureBootstrapped();
  void workerLoop();
  bool doStartCapture();
  void doStopCapture();
  void pollMessages(const FrameCallback &callback);
  void drainRx();
  void enableEcnrIfNeeded();
  void disableEcnrIfOurs();

  void *handle_ = nullptr;
  fn_setup setup_ = nullptr;
  fn_getpno getpno_ = nullptr;
  fn_setinfo setinfo_ = nullptr;
  fn_regnode regnode_ = nullptr;
  fn_rcv rcv_ = nullptr;
  fn_vin_getdev getDev_ = nullptr;
  fn_vin_add add_ = nullptr;
  fn_vin_start vinStart_ = nullptr;
  fn_vin_stop vinStop_ = nullptr;
  fn_ecnr_issup ecnrIsSupported_ = nullptr;
  fn_ecnr_isen ecnrIsEnabled_ = nullptr;
  fn_ecnr_enable ecnrEnable_ = nullptr;
  fn_ecnr_disable ecnrDisable_ = nullptr;

  std::mutex mu_;
  std::condition_variable cv_;
  std::thread thread_;
  bool threadStarted_ = false;
  bool bootstrapDone_ = false;
  bool bootOk_ = false;
  bool quitting_ = false;
  bool startPending_ = false;
  bool startDone_ = false;
  bool startOk_ = false;
  bool stopPending_ = false;
  bool stopDone_ = false;
  bool capturingWorker_ = false;
  bool captureActive_ = false;
  FrameCallback frameCb_;

  /* Worker-thread-only state. */
  uint8_t *buffers_[kBufCount] = {};
  unsigned short bufIds_[kBufCount] = {};
  unsigned short listId_ = 0;
  unsigned devId_ = 0;
  int curIndex_ = 0;
  bool ecnrEnabledByUs_ = false;
  int addFailLogs_ = 0;
  int mismatchLogs_ = 0;
  unsigned long frames_ = 0;
};

SoundVoiceIn::~SoundVoiceIn() { shutdown(); }

bool SoundVoiceIn::ensureBootstrapped() {
  std::lock_guard<std::mutex> libLock(g_acuaBootstrapMutex);
  if (!dlopen("/fs/sd0/libcpp.so.4", RTLD_NOW | RTLD_GLOBAL)) {
    logf("microphone: SoundVoiceIn libcpp preload failed: %s", dlerror());
  }
  handle_ = dlopen("/fs/sd0/libacua.so", RTLD_NOW | RTLD_GLOBAL);
  if (!handle_) {
    logf("microphone: SoundVoiceIn dlopen libacua failed: %s", dlerror());
    return false;
  }
  unsigned base = (unsigned)dlsym(handle_, "_sys_GetPno") - kOffGetPno;
  if (acua_gotfix_apply(handle_, base) < 0) {
    logf("microphone: SoundVoiceIn GOT repair failed (base 0x%08x)", base);
    return false;
  }

  setup_ = reinterpret_cast<fn_setup>(dlsym(handle_, "_sys_SetupMM21API"));
  getpno_ = reinterpret_cast<fn_getpno>(dlsym(handle_, "_sys_GetPno"));
  setinfo_ = reinterpret_cast<fn_setinfo>(dlsym(handle_, "_sys_SetThreadInfo"));
  regnode_ = reinterpret_cast<fn_regnode>(
      dlsym(handle_, "ArtMsg_RegisterNode_mm21"));
  rcv_ = reinterpret_cast<fn_rcv>(dlsym(handle_, "_sys_RcvMsg"));
  getDev_ = reinterpret_cast<fn_vin_getdev>(
      dlsym(handle_, "VoiceIn_GetDevID"));
  add_ = reinterpret_cast<fn_vin_add>(dlsym(handle_, "VoiceIn_AddBuffer"));
  vinStart_ = reinterpret_cast<fn_vin_start>(dlsym(handle_, "VoiceIn_Start"));
  vinStop_ = reinterpret_cast<fn_vin_stop>(dlsym(handle_, "VoiceIn_Stop"));
  ecnrIsSupported_ = reinterpret_cast<fn_ecnr_issup>(
      dlsym(handle_, "ECNR_IsSupported"));
  ecnrIsEnabled_ = reinterpret_cast<fn_ecnr_isen>(
      dlsym(handle_, "ECNR_IsEnabled"));
  ecnrEnable_ = reinterpret_cast<fn_ecnr_enable>(
      dlsym(handle_, "ECNR_Enable"));
  ecnrDisable_ = reinterpret_cast<fn_ecnr_disable>(
      dlsym(handle_, "ECNR_Disable"));

  if (!setup_ || !getpno_ || !setinfo_ || !regnode_ || !rcv_ || !getDev_ ||
      !add_ || !vinStart_ || !vinStop_) {
    logf("microphone: SoundVoiceIn missing libacua symbols");
    return false;
  }

  int r = setup_();
  if (r != 0) {
    logf("microphone: SoundVoiceIn SetupMM21API failed: %d", r);
    return false;
  }
  r = setinfo_(kPno, (unsigned)getpid(), (unsigned)pthread_self(), 0);
  if (r != 0) {
    logf("microphone: SoundVoiceIn SetThreadInfo failed: %d", r);
    return false;
  }
  unsigned short pno = getpno_();
  if (pno != kPno) {
    logf("microphone: SoundVoiceIn GetPno got 0x%04x (wanted 0x%04x)",
         pno, kPno);
    return false;
  }
  r = regnode_(kPno, (int)getpid(), (int)pthread_self());
  if (r != 0) {
    logf("microphone: SoundVoiceIn ArtMsg node register failed: %d", r);
    return false;
  }
  logf("microphone: Sound VoiceIn ready (pno 0x%04x)", kPno);
  return true;
}

bool SoundVoiceIn::startCapture(FrameCallback callback) {
  std::unique_lock<std::mutex> lock(mu_);
  if (quitting_) {
    return false;
  }
  if (!threadStarted_) {
    threadStarted_ = true;
    bootstrapDone_ = false;
    bootOk_ = false;
    thread_ = std::thread([this]() { workerLoop(); });
    cv_.wait(lock, [this]() { return bootstrapDone_ || quitting_; });
    if (!bootOk_) {
      return false;
    }
  } else if (!bootstrapDone_ || !bootOk_) {
    return false;
  }
  if (capturingWorker_ || startPending_) {
    logf("microphone: SoundVoiceIn already capturing");
    return false;
  }
  frameCb_ = std::move(callback);
  startPending_ = true;
  startDone_ = false;
  startOk_ = false;
  cv_.notify_all();
  while (!startDone_ && !quitting_) {
    cv_.wait_for(lock, std::chrono::milliseconds(100));
  }
  if (!startDone_) {
    return false;
  }
  captureActive_ = startOk_;
  return startOk_;
}

void SoundVoiceIn::stopCapture() {
  std::unique_lock<std::mutex> lock(mu_);
  if (!threadStarted_ || !bootOk_) {
    return;
  }
  if (!capturingWorker_ && !startPending_) {
    captureActive_ = false;
    frameCb_ = nullptr;
    return;
  }
  stopPending_ = true;
  stopDone_ = false;
  cv_.notify_all();
  while (!stopDone_ && !quitting_) {
    cv_.wait_for(lock, std::chrono::milliseconds(50));
  }
  captureActive_ = false;
  frameCb_ = nullptr;
}

void SoundVoiceIn::shutdown() {
  {
    std::lock_guard<std::mutex> lock(mu_);
    if (!threadStarted_) {
      return;
    }
    quitting_ = true;
  }
  cv_.notify_all();
  if (thread_.joinable()) {
    thread_.join();
  }
  threadStarted_ = false;
  for (int i = 0; i < kBufCount; ++i) {
    if (buffers_[i] != nullptr) {
      free(buffers_[i]);
      buffers_[i] = nullptr;
    }
  }
}

void SoundVoiceIn::workerLoop() {
  bool ok = ensureBootstrapped();
  {
    std::lock_guard<std::mutex> lock(mu_);
    bootstrapDone_ = true;
    bootOk_ = ok;
  }
  cv_.notify_all();
  if (!ok) {
    return;
  }

  FrameCallback callback;
  for (;;) {
    bool doStart = false;
    bool doStop = false;
    bool doPoll = false;
    {
      std::unique_lock<std::mutex> lock(mu_);
      if (quitting_) {
        if (capturingWorker_) {
          doStop = true;
        } else {
          break;
        }
      } else if (startPending_) {
        startPending_ = false;
        doStart = true;
        callback = frameCb_;
      } else if (stopPending_) {
        stopPending_ = false;
        doStop = true;
      } else if (capturingWorker_) {
        cv_.wait_for(lock, std::chrono::milliseconds(2));
        if (quitting_) {
          if (capturingWorker_) {
            doStop = true;
          } else {
            break;
          }
        } else if (startPending_ || stopPending_) {
          continue;
        } else {
          doPoll = true;
        }
      } else {
        cv_.wait(lock, [this]() {
          return quitting_ || startPending_ || stopPending_;
        });
        continue;
      }
    }

    if (doStart) {
      bool started = doStartCapture();
      {
        std::lock_guard<std::mutex> lock(mu_);
        capturingWorker_ = started;
        startOk_ = started;
        startDone_ = true;
      }
      cv_.notify_all();
    } else if (doStop) {
      doStopCapture();
      bool quitNow = false;
      {
        std::lock_guard<std::mutex> lock(mu_);
        capturingWorker_ = false;
        stopDone_ = true;
        quitNow = quitting_;
      }
      cv_.notify_all();
      if (quitNow) {
        break;
      }
    } else if (doPoll) {
      pollMessages(callback);
    }
  }
}

void SoundVoiceIn::drainRx() {
  if (!rcv_) {
    return;
  }
  uint8_t tmp[kRingBytes];
  while (rcv_(kPno, (unsigned short)sizeof(tmp), tmp, 1) == 1) {
  }
}

void SoundVoiceIn::enableEcnrIfNeeded() {
  ecnrEnabledByUs_ = false;
  const char *env = getenv("AA_MIC_ECNR");
  if (env != nullptr && *env != '\0' && strcmp(env, "0") == 0) {
    logf("microphone: Sound ECNR disabled by AA_MIC_ECNR=0");
    return;
  }
  if (!ecnrEnable_ || !ecnrIsEnabled_) {
    logf("microphone: Sound ECNR API unavailable; continuing without ECNR");
    return;
  }
  unsigned supported = 3;
  if (ecnrIsSupported_ && ecnrIsSupported_(&supported) == 0) {
    logf("microphone: Sound ECNR supported=%u", supported);
    if (supported == 3) {
      logf("microphone: Sound ECNR reports unsupported; continuing raw");
      return;
    }
  }
  unsigned mode = 3, param = 3;
  if (ecnrIsEnabled_(&mode, &param) == 0 && mode <= 2 && param <= 2) {
    logf("microphone: Sound ECNR already enabled (mode=%u param=%u)",
         mode, param);
    return;
  }
  int r = ecnrEnable_(1, 0);
  if (r != 0) {
    logf("microphone: Sound ECNR enable failed: %d", r);
    return;
  }
  for (int i = 0; i < 60; ++i) {
    usleep(10000);
    mode = 3;
    param = 3;
    if (ecnrIsEnabled_(&mode, &param) == 0 && mode <= 2 && param <= 2) {
      ecnrEnabledByUs_ = true;
      logf("microphone: Sound ECNR active (mode=%u param=%u)", mode, param);
      return;
    }
  }
  logf("microphone: Sound ECNR enable timed out; using no-effect filter");
}

void SoundVoiceIn::disableEcnrIfOurs() {
  if (!ecnrEnabledByUs_) {
    return;
  }
  ecnrEnabledByUs_ = false;
  if (!ecnrDisable_) {
    return;
  }
  int r = ecnrDisable_();
  logf("microphone: Sound ECNR disable -> %d", r);
  if (ecnrIsEnabled_) {
    for (int i = 0; i < 40; ++i) {
      usleep(10000);
      unsigned mode = 0, param = 0;
      if (ecnrIsEnabled_(&mode, &param) == 0 && mode > 2 && param > 2) {
        break;
      }
    }
  }
}

bool SoundVoiceIn::doStartCapture() {
  drainRx();
  enableEcnrIfNeeded();

  if (buffers_[0] == nullptr) {
    for (int i = 0; i < kBufCount; ++i) {
      buffers_[i] = static_cast<uint8_t *>(malloc(kBufBytes));
      if (buffers_[i] == nullptr) {
        logf("microphone: SoundVoiceIn buffer allocation failed");
        disableEcnrIfOurs();
        return false;
      }
      memset(buffers_[i], 0, kBufBytes);
    }
  }

  unsigned dev = 0;
  int r = getDev_(1, &dev);
  if (r != 0) {
    logf("microphone: Sound VoiceIn_GetDevID(1) failed: %d", r);
    disableEcnrIfOurs();
    return false;
  }
  devId_ = dev;
  listId_ = 0;
  curIndex_ = 0;
  frames_ = 0;
  addFailLogs_ = 0;
  mismatchLogs_ = 0;

  for (int i = 0; i < kBufCount; ++i) {
    VinDesc desc;
    desc.type = (i == 0) ? 0u : 1u;
    desc.reserved = 0;
    desc.buffer = buffers_[i];
    desc.size = (unsigned)kBufBytes;
    bufIds_[i] = 0xffff;
    int rr = add_(kPno, &desc, &listId_, &bufIds_[i], devId_, kRate,
                  kFmtPacked, 0, 0);
    if (rr != 0) {
      logf("microphone: Sound VoiceIn_AddBuffer[%d] failed: %d", i, rr);
      if (listId_ != 0) {
        vinStop_(listId_, devId_, 0, 0);
      }
      listId_ = 0;
      disableEcnrIfOurs();
      return false;
    }
  }

  unsigned packed = (static_cast<unsigned>(listId_) << 16) | kPno;
  r = vinStart_(packed, 0, devId_, 0, 0);
  if (r != 0) {
    logf("microphone: Sound VoiceIn_Start failed: %d", r);
    if (listId_ != 0) {
      vinStop_(listId_, devId_, 0, 0);
    }
    listId_ = 0;
    disableEcnrIfOurs();
    return false;
  }

  logf("microphone: Sound VoiceIn capture started (list=%u dev=%u, "
       "16 kHz mono s16, %dx%zu B, ECNR %s)",
       (unsigned)listId_, devId_, kBufCount, kBufBytes,
       ecnrEnabledByUs_ ? "on" : (getenv("AA_MIC_ECNR") != nullptr &&
                                  strcmp(getenv("AA_MIC_ECNR"), "0") == 0
                                      ? "off"
                                      : "not-active"));
  return true;
}

void SoundVoiceIn::doStopCapture() {
  if (listId_ != 0) {
    int r = vinStop_(listId_, devId_, 0, 0);
    logf("microphone: Sound VoiceIn_Stop -> %d", r);
    listId_ = 0;
  }
  logf("microphone: Sound VoiceIn captured %lu frames", frames_);
  frames_ = 0;
  disableEcnrIfOurs();
  drainRx();
}

void SoundVoiceIn::pollMessages(const FrameCallback &callback) {
  uint8_t rbuf[kRingBytes];
  for (int n = 0; n < 64; ++n) {
    int rr = rcv_(kPno, (unsigned short)sizeof(rbuf), rbuf, 1);
    if (rr != 1) {
      break;
    }
    unsigned short cmd = (unsigned short)(rbuf[8] | (rbuf[9] << 8));
    if (cmd != 0xbe01u) {
      /* 0xbe02 / ECNR notices (0xdf01/0xdf02) are not PCM. */
      continue;
    }
    unsigned short lid = (unsigned short)(rbuf[0x10] | (rbuf[0x11] << 8));
    unsigned short bid = (unsigned short)(rbuf[0x12] | (rbuf[0x13] << 8));
    if (curIndex_ < 0 || curIndex_ >= kBufCount || lid != listId_ ||
        bid != bufIds_[curIndex_]) {
      if (mismatchLogs_++ < 3) {
        logf("microphone: Sound VoiceIn mismatch list=0x%04x/0x%04x "
             "buf=0x%04x idx=%d expect=0x%04x",
             lid, (unsigned)listId_, bid, curIndex_,
             (curIndex_ >= 0 && curIndex_ < kBufCount)
                 ? (unsigned)bufIds_[curIndex_]
                 : 0xffffu);
      }
      continue;
    }
    int idx = curIndex_;
    if (callback) {
      callback(buffers_[idx], kBufBytes);
    }
    if (++frames_ == 1) {
      logf("microphone: Sound VoiceIn first frame (%zu bytes)", kBufBytes);
    }
    VinDesc desc;
    desc.type = 1;
    desc.reserved = 0;
    desc.buffer = buffers_[idx];
    desc.size = (unsigned)kBufBytes;
    int r = add_(kPno, &desc, &listId_, &bufIds_[idx], devId_, kRate,
                kFmtPacked, 0, 0);
    if (r != 0) {
      if (addFailLogs_++ < 3) {
        logf("microphone: Sound VoiceIn re-add[%d] failed: %d", idx, r);
      }
    }
    curIndex_ = (idx + 1) % kBufCount;
  }
}

/*
 * Microphone source channel (ChannelId::MEDIA_SOURCE_MICROPHONE).
 *
 * The phone opens this channel only when a voice session is active (for
 * example after its own "Hey Google"/"OK Google" hotword detector fires).
 * We capture 16 kHz mono S16LE PCM, send it upstream in 20 ms frames with
 * the AV_MEDIA_WITH_TIMESTAMP header, and honour the phone's credit window
 * and ACK indications.
 *
 * Capture source selection:
 *   default              Sound.exe VoiceIn/ECNR capture (Sound service)
 *   AA_MIC_RAW=1         bypass Sound and read ALSA pcmC0D0c directly
 *   AA_MIC_ECNR=0        keep Sound VoiceIn but do not enable its ECNR
 *   AA_MIC_FILE=<path>   stream raw 16 kHz mono S16LE PCM from a file
 *                        (synthetic bench source; continuous silence after
 *                        EOF unless AA_MIC_FILE_LOOP=1)
 *   AA_MIC_DEVICE=...    ALSA fallback device: "preferred" or "card,dev"
 *                        (default 0,0 / pcmPreferredc on this target)
 *
 * Audio is captured into a bounded ring.  The asio microphone strand
 * drains complete 20 ms frames according to the phone's max_unacked window,
 * dropping stale queued audio if the phone stops acknowledging rather than
 * letting latency grow without bound.
 */
class MicrophoneSource
    : public aasdk::channel::mediasource::IMediaSourceServiceEventHandler,
      public std::enable_shared_from_this<MicrophoneSource> {
 public:
  MicrophoneSource(boost::asio::io_service &ioService,
                   boost::asio::io_service::strand &strand,
                   aasdk::messenger::IMessenger::Pointer messenger,
                   std::shared_ptr<SoundVoiceIn> voiceIn)
      : strand_(strand), timer_(ioService), voiceIn_(std::move(voiceIn)) {
    service_ =
        std::make_shared<aasdk::channel::mediasource::MediaSourceService>(
            strand_, messenger,
            aasdk::messenger::ChannelId::MEDIA_SOURCE_MICROPHONE);
  }

  ~MicrophoneSource() { stop(); }

  void start() { service_->receive(shared_from_this()); }

  void stop() {
    open_ = false;
    unacked_ = 0;
    maxUnacked_ = 1;
    timer_.cancel();
    stopCapture();
  }

  void onChannelOpenRequest(
      const aap_protobuf::service::control::message::ChannelOpenRequest
          &request) override {
    logf("microphone: open request priority %d service %d",
         (int)request.priority(), (int)request.service_id());

    aap_protobuf::service::control::message::ChannelOpenResponse response;
    response.set_status(aap_protobuf::shared::MessageStatus::STATUS_SUCCESS);

    auto promise = aasdk::channel::SendPromise::defer(strand_);
    promise->then([]() { logf("microphone: open response sent"); },
                  [](const aasdk::error::Error &e) {
                    logf("microphone: open response failed: %s", e.what());
                  });
    service_->sendChannelOpenResponse(response, std::move(promise));

    service_->receive(shared_from_this());
  }

  void onMediaChannelSetupRequest(
      const aap_protobuf::service::media::shared::message::Setup &request)
      override {
    logf("microphone: setup request codec %d", (int)request.type());

    aap_protobuf::service::media::shared::message::Config response;
    response.set_status(
        aap_protobuf::service::media::shared::message::Config::STATUS_READY);
    response.set_max_unacked(1);
    response.add_configuration_indices(0);

    auto promise = aasdk::channel::SendPromise::defer(strand_);
    promise->then([]() { logf("microphone: setup response sent (READY)"); },
                  [](const aasdk::error::Error &e) {
                    logf("microphone: setup response failed: %s", e.what());
                  });
    service_->sendChannelSetupResponse(response, std::move(promise));

    service_->receive(shared_from_this());
  }

  void onMediaSourceOpenRequest(
      const aap_protobuf::service::media::source::message::MicrophoneRequest
          &request) override {
    logf("microphone: request open=%d anc=%d ec=%d max_unacked=%d",
         (int)request.open(), (int)request.anc_enabled(),
         (int)request.ec_enabled(),
         request.has_max_unacked() ? (int)request.max_unacked() : -1);

    if (!request.open()) {
      open_ = false;
      unacked_ = 0;
      maxUnacked_ = 1;
      timer_.cancel();
      stopCapture();
      sendOpenResponse(0);
      service_->receive(shared_from_this());
      return;
    }

    /* A repeated OPEN replaces the prior capture generation. */
    open_ = false;
    timer_.cancel();
    stopCapture();
    unacked_ = 0;
    maxUnacked_ = 1;
    int requested = request.has_max_unacked() ? request.max_unacked() : 1;
    if (requested < 1) {
      requested = 1;
    } else if (requested > 24) {
      requested = 24;
    }
    maxUnacked_ = requested;

    if (!startCapture()) {
      logf("microphone: capture open failed");
      sendOpenResponse(1);
      service_->receive(shared_from_this());
      return;
    }

    open_ = true;
    sendOpenResponse(0);
    service_->receive(shared_from_this());
  }

  void onMediaChannelAckIndication(
      const aap_protobuf::service::media::source::message::Ack &ack) override {
    if (ack.session_id() != sessionId_) {
      vlogf("microphone: ack for other session %d", (int)ack.session_id());
    } else if (unacked_ > 0) {
      uint32_t count = 0;
      if (ack.receive_timestamp_ns_size() > 0) {
        count = (uint32_t)ack.receive_timestamp_ns_size();
      } else if (ack.has_ack()) {
        count = ack.ack();
      }
      if (count > 0) {
        uint32_t dec = std::min<uint32_t>(count, (uint32_t)unacked_);
        unacked_ -= (int)dec;
        if (open_ && unacked_ < maxUnacked_) {
          pump();
        }
      }
    }
    service_->receive(shared_from_this());
  }

  void onChannelError(const aasdk::error::Error &e) override {
    logf("microphone: channel error: %s", e.what());
    open_ = false;
    timer_.cancel();
    stopCapture();
  }

 private:
  static constexpr size_t kFrameBytes = 640;  /* 20 ms at 16 kHz mono s16 */
  static constexpr int kRingFrames = 32;      /* ~640 ms; absorbs Sound bursts */

  void sendOpenResponse(int status) {
    aap_protobuf::service::media::source::message::MicrophoneResponse response;
    response.set_status(status);
    response.set_session_id(sessionId_);
    auto self = shared_from_this();
    auto promise = aasdk::channel::SendPromise::defer(strand_);
    promise->then(
        [self, status]() {
          logf("microphone: response sent (status %d)", status);
          if (self->open_) {
            self->schedulePump();
          }
        },
        [self](const aasdk::error::Error &e) {
          logf("microphone: response failed: %s", e.what());
          if (self->open_) {
            self->open_ = false;
            self->stopCapture();
          }
        });
    service_->sendMicrophoneOpenResponse(response, std::move(promise));
  }

  void schedulePump() {
    if (!open_) {
      return;
    }
    timer_.expires_from_now(boost::posix_time::milliseconds(10));
    auto self = shared_from_this();
    timer_.async_wait(strand_.wrap([self](const boost::system::error_code &ec) {
      if (ec || !self->open_) {
        return;
      }
      self->pump();
      if (self->open_) {
        self->schedulePump();
      }
    }));
  }

  void pump() {
    uint8_t frame[kFrameBytes];
    while (open_ && unacked_ < maxUnacked_) {
      if (!popFrame(frame)) {
        break;
      }
      aasdk::common::Data data(frame, frame + kFrameBytes);
      uint64_t timestamp =
          std::chrono::duration_cast<std::chrono::microseconds>(
              std::chrono::steady_clock::now().time_since_epoch())
              .count();
      ++unacked_;
      auto self = shared_from_this();
      auto promise = aasdk::channel::SendPromise::defer(strand_);
      promise->then([]() {},
                    [self](const aasdk::error::Error &e) {
                      logf("microphone: send failed: %s", e.what());
                      if (self->unacked_ > 0) {
                        --self->unacked_;
                      }
                    });
      service_->sendMediaSourceWithTimestampIndication(
          timestamp, std::move(data), std::move(promise));
    }
  }

  bool popFrame(uint8_t *out) {
    std::lock_guard<std::mutex> lock(ringMutex_);
    if (ringCount_ == 0) {
      return false;
    }
    memcpy(out, ring_[ringHead_], kFrameBytes);
    ringHead_ = (ringHead_ + 1) % kRingFrames;
    --ringCount_;
    return true;
  }

  void pushFrame(const uint8_t *data) {
    std::lock_guard<std::mutex> lock(ringMutex_);
    if (ringCount_ == kRingFrames) {
      ringHead_ = (ringHead_ + 1) % kRingFrames;
      --ringCount_;
    }
    int tail = (ringHead_ + ringCount_) % kRingFrames;
    memcpy(ring_[tail], data, kFrameBytes);
    ++ringCount_;
  }

  bool parseDevice() {
    card_ = 0;
    dev_ = 0;
    usePreferred_ = false;
    const char *env = getenv("AA_MIC_DEVICE");
    if (env == nullptr || *env == '\0') {
      return true;
    }
    if (strcmp(env, "preferred") == 0) {
      usePreferred_ = true;
      return true;
    }
    int card = 0, dev = 0;
    if (sscanf(env, "%d,%d", &card, &dev) == 2 && card >= 0 && dev >= 0) {
      card_ = card;
      dev_ = dev;
      return true;
    }
    logf("microphone: bad AA_MIC_DEVICE='%s' (expected preferred or card,dev)",
         env);
    return false;
  }

  bool startCapture() {
    stopCapture();
    useVoiceIn_ = false;
    const char *filePath = getenv("AA_MIC_FILE");
    if ((filePath == nullptr || *filePath == '\0') &&
        getenv("AA_MIC_RAW") == nullptr && voiceIn_) {
      {
        std::lock_guard<std::mutex> lock(ringMutex_);
        ringHead_ = 0;
        ringCount_ = 0;
      }
      std::weak_ptr<MicrophoneSource> weak = weak_from_this();
      bool ok = voiceIn_->startCapture(
          [weak](const uint8_t *data, size_t bytes) {
            auto self = weak.lock();
            if (!self) {
              return;
            }
            size_t off = 0;
            while (off + kFrameBytes <= bytes) {
              self->pushFrame(data + off);
              off += kFrameBytes;
            }
          });
      if (ok) {
        useVoiceIn_ = true;
        return true;
      }
      logf("microphone: Sound VoiceIn unavailable; falling back to raw ALSA");
    }
    useFile_ = false;
    fileFd_ = -1;
    if (filePath != nullptr && *filePath != '\0') {
      fileFd_ = ::open(filePath, O_RDONLY);
      if (fileFd_ < 0) {
        logf("microphone: cannot open AA_MIC_FILE '%s': errno %d", filePath,
             errno);
        return false;
      }
      useFile_ = true;
      loopFile_ = getenv("AA_MIC_FILE_LOOP") != nullptr;
      logf("microphone: capture source file '%s'%s", filePath,
           loopFile_ ? " (loop)" : "");
    } else {
      if (!parseDevice()) {
        return false;
      }
      snd_pcm_t *pcm = nullptr;
      int card = card_;
      int dev = dev_;
      errno = 0;
      int r = usePreferred_
                  ? snd_pcm_open_preferred(&pcm, &card, &dev,
                                           SND_PCM_OPEN_CAPTURE)
                  : snd_pcm_open(&pcm, card, dev, SND_PCM_OPEN_CAPTURE);
      if (r < 0) {
        logf("microphone: capture open card=%d dev=%d failed: %s (%d)",
             card, dev, snd_strerror(r), r);
        return false;
      }
      snd_pcm_plugin_set_disable(pcm, PLUGIN_DISABLE_MMAP);
      snd_pcm_channel_info_t ci;
      memset(&ci, 0, sizeof(ci));
      ci.channel = SND_PCM_CHANNEL_CAPTURE;
      r = snd_pcm_plugin_info(pcm, &ci);
      if (r < 0) {
        logf("microphone: plugin_info failed: %s (%d)", snd_strerror(r), r);
        snd_pcm_close(pcm);
        return false;
      }
      const int rate = 16000;
      const int voices = 1;
      const int frameBytes = voices * 2;
      int frag = rate * frameBytes * 20 / 1000;
      if (ci.min_fragment_size > 0 && frag < ci.min_fragment_size) {
        frag = ci.min_fragment_size;
      }
      if (ci.max_fragment_size > 0 && frag > ci.max_fragment_size) {
        frag = ci.max_fragment_size;
      }
      if (frag < frameBytes) {
        frag = frameBytes;
      }
      frag -= frag % frameBytes;
      if (frag < frameBytes) {
        frag = frameBytes;
      }
      snd_pcm_channel_params_t params;
      memset(&params, 0, sizeof(params));
      params.channel = SND_PCM_CHANNEL_CAPTURE;
      params.mode = SND_PCM_MODE_BLOCK;
      params.start_mode = SND_PCM_START_FULL;
      params.stop_mode = SND_PCM_STOP_STOP;
      params.format.interleave = 1;
      params.format.format = SND_PCM_SFMT_S16_LE;
      params.format.rate = rate;
      params.format.voices = voices;
      params.buf.block.frag_size = frag;
      params.buf.block.frags_min = 2;
      params.buf.block.frags_max = 4;
      snprintf(params.sw_mixer_subchn_name,
               sizeof(params.sw_mixer_subchn_name), "aa-mic");
      r = snd_pcm_plugin_params(pcm, &params);
      if (r < 0) {
        logf("microphone: params failed: %s (%d) why_failed=%u",
             snd_strerror(r), r, (unsigned)params.why_failed);
        snd_pcm_close(pcm);
        return false;
      }
      snd_pcm_channel_setup_t setup;
      memset(&setup, 0, sizeof(setup));
      setup.channel = SND_PCM_CHANNEL_CAPTURE;
      r = snd_pcm_plugin_setup(pcm, &setup);
      if (r < 0) {
        logf("microphone: setup failed: %s (%d)", snd_strerror(r), r);
        snd_pcm_close(pcm);
        return false;
      }
      r = snd_pcm_plugin_prepare(pcm, SND_PCM_CHANNEL_CAPTURE);
      if (r < 0) {
        logf("microphone: prepare failed: %s (%d)", snd_strerror(r), r);
        snd_pcm_close(pcm);
        return false;
      }
      int fd = snd_pcm_file_descriptor(pcm, SND_PCM_CHANNEL_CAPTURE);
      if (fd < 0) {
        logf("microphone: file_descriptor failed: %s (%d)", snd_strerror(fd),
             fd);
        snd_pcm_close(pcm);
        return false;
      }
      pcm_ = pcm;
      pcmFd_ = fd;
      card_ = card;
      dev_ = dev;
      logf("microphone: opened capture card %d dev %d%s %d Hz %d ch frag %d",
           card, dev, usePreferred_ ? " (preferred)" : "",
           setup.format.rate > 0 ? setup.format.rate : rate,
           setup.format.voices > 0 ? setup.format.voices : voices,
           setup.buf.block.frag_size > 0 ? setup.buf.block.frag_size : frag);
    }

    {
      std::lock_guard<std::mutex> lock(ringMutex_);
      ringHead_ = 0;
      ringCount_ = 0;
    }
    captureStop_.store(false);
    try {
      captureThread_ = std::thread([this]() { captureLoop(); });
    } catch (const std::exception &e) {
      logf("microphone: capture thread failed: %s", e.what());
      closeCaptureResources();
      return false;
    }
    return true;
  }

  void stopCapture() {
    if (useVoiceIn_) {
      useVoiceIn_ = false;
      if (voiceIn_) {
        voiceIn_->stopCapture();
      }
    }
    captureStop_.store(true);
    if (captureThread_.joinable() &&
        captureThread_.get_id() != std::this_thread::get_id()) {
      captureThread_.join();
    }
    closeCaptureResources();
    {
      std::lock_guard<std::mutex> lock(ringMutex_);
      ringHead_ = 0;
      ringCount_ = 0;
    }
  }

  void closeCaptureResources() {
    if (pcm_ != nullptr) {
      snd_pcm_plugin_flush(pcm_, SND_PCM_CHANNEL_CAPTURE);
      snd_pcm_close(pcm_);
      pcm_ = nullptr;
      pcmFd_ = -1;
    }
    if (fileFd_ >= 0) {
      ::close(fileFd_);
      fileFd_ = -1;
    }
  }

  void captureLoop() {
    if (useFile_) {
      fileLoop();
    } else {
      alsaLoop();
    }
  }

  void fileLoop() {
    uint8_t frame[kFrameBytes];
    auto next = std::chrono::steady_clock::now();
    while (!captureStop_.load()) {
      memset(frame, 0, sizeof(frame));
      if (fileFd_ >= 0) {
        ssize_t n = ::read(fileFd_, frame, kFrameBytes);
        if (n == 0 && loopFile_) {
          ::lseek(fileFd_, 0, SEEK_SET);
          n = ::read(fileFd_, frame, kFrameBytes);
        }
        if (n < 0 && errno != EINTR) {
          logf("microphone: file read failed: errno %d", errno);
          break;
        }
      }
      pushFrame(frame);
      next += std::chrono::milliseconds(20);
      auto now = std::chrono::steady_clock::now();
      if (next < now) {
        next = now;
      }
      while (!captureStop_.load()) {
        auto now = std::chrono::steady_clock::now();
        if (now >= next) {
          break;
        }
        auto remaining = next - now;
        if (remaining > std::chrono::milliseconds(5)) {
          remaining = std::chrono::milliseconds(5);
        }
        std::this_thread::sleep_for(remaining);
      }
    }
  }

  void alsaLoop() {
    uint8_t frame[kFrameBytes];
    size_t have = 0;
    while (!captureStop_.load()) {
      fd_set rfds;
      FD_ZERO(&rfds);
      FD_SET(pcmFd_, &rfds);
      struct timeval tv;
      tv.tv_sec = 0;
      tv.tv_usec = 20000;
      int sel = select(pcmFd_ + 1, &rfds, nullptr, nullptr, &tv);
      if (sel < 0) {
        if (errno == EINTR) {
          continue;
        }
        logf("microphone: capture select failed: errno %d", errno);
        break;
      }
      if (sel == 0) {
        continue;
      }
      ssize_t n = snd_pcm_plugin_read(pcm_, frame + have, kFrameBytes - have);
      if (n > 0) {
        have += (size_t)n;
        while (have >= kFrameBytes) {
          pushFrame(frame);
          if (have > kFrameBytes) {
            memmove(frame, frame + kFrameBytes, have - kFrameBytes);
          }
          have -= kFrameBytes;
        }
      } else if (n < 0 && errno != EAGAIN && errno != EINTR) {
        snd_pcm_channel_status_t status;
        memset(&status, 0, sizeof(status));
        status.channel = SND_PCM_CHANNEL_CAPTURE;
        snd_pcm_plugin_status(pcm_, &status);
        logf("microphone: capture read failed: errno %d status %d overrun %d",
             errno, status.status, status.overrun);
        break;
      }
    }
  }

  boost::asio::io_service::strand &strand_;
  boost::asio::deadline_timer timer_;
  std::shared_ptr<SoundVoiceIn> voiceIn_;
  aasdk::channel::mediasource::IMediaSourceService::Pointer service_;

  bool open_ = false;
  int maxUnacked_ = 1;
  int unacked_ = 0;
  int32_t sessionId_ = 0;

  int card_ = 0;
  int dev_ = 0;
  bool usePreferred_ = false;
  bool useFile_ = false;
  bool useVoiceIn_ = false;
  bool loopFile_ = false;
  int fileFd_ = -1;
  snd_pcm_t *pcm_ = nullptr;
  int pcmFd_ = -1;
  std::thread captureThread_;
  std::atomic<bool> captureStop_{false};

  std::mutex ringMutex_;
  uint8_t ring_[kRingFrames][kFrameBytes];
  int ringHead_ = 0;
  int ringCount_ = 0;
};

/*
 * Media playback status channel (ChannelId::MEDIA_PLAYBACK_STATUS).
 *
 * The phone also requires this channel before it starts projection.  We
 * only acknowledge the open and absorb metadata/playback updates; the
 * OEM HMI owns media browsing.
 */
class MediaPlayback
    : public aasdk::channel::mediaplaybackstatus::
          IMediaPlaybackStatusServiceEventHandler,
      public std::enable_shared_from_this<MediaPlayback> {
 public:
  MediaPlayback(boost::asio::io_service::strand &strand,
                aasdk::messenger::IMessenger::Pointer messenger)
      : strand_(strand) {
    service_ = std::make_shared<
        aasdk::channel::mediaplaybackstatus::MediaPlaybackStatusService>(
        strand_, messenger);
  }

  void start() { service_->receive(shared_from_this()); }

  void onChannelOpenRequest(
      const aap_protobuf::service::control::message::ChannelOpenRequest
          &request) override {
    logf("playback: open request priority %d service %d",
         (int)request.priority(), (int)request.service_id());

    aap_protobuf::service::control::message::ChannelOpenResponse response;
    response.set_status(aap_protobuf::shared::MessageStatus::STATUS_SUCCESS);

    auto promise = aasdk::channel::SendPromise::defer(strand_);
    promise->then([]() { logf("playback: open response sent"); },
                  [](const aasdk::error::Error &e) {
                    logf("playback: open response failed: %s", e.what());
                  });
    service_->sendChannelOpenResponse(response, std::move(promise));

    service_->receive(shared_from_this());
  }

  void onMetadataUpdate(
      const aap_protobuf::service::mediaplayback::message::
          MediaPlaybackMetadata &) override {
    service_->receive(shared_from_this());
  }

  void onPlaybackUpdate(
      const aap_protobuf::service::mediaplayback::message::
          MediaPlaybackStatus &) override {
    service_->receive(shared_from_this());
  }

  void onChannelError(const aasdk::error::Error &e) override {
    logf("playback: channel error: %s", e.what());
  }

 private:
  boost::asio::io_service::strand &strand_;
  aasdk::channel::mediaplaybackstatus::IMediaPlaybackStatusService::Pointer
      service_;
};

/*
 * Sensor source channel (ChannelId::SENSOR).
 *
 * The phone refuses to start projection unless the head unit advertises
 * the driving-status and night-mode sensors, so this channel is not
 * optional.  We report an unrestricted (parked) driving status and day
 * mode, which is what the phone needs to begin sending video.
 */
class SensorSource
    : public aasdk::channel::sensorsource::ISensorSourceServiceEventHandler,
      public std::enable_shared_from_this<SensorSource> {
 public:
  SensorSource(boost::asio::io_service::strand &strand,
               aasdk::messenger::IMessenger::Pointer messenger)
      : strand_(strand) {
    service_ =
        std::make_shared<aasdk::channel::sensorsource::SensorSourceService>(
            strand_, messenger);
  }

  void start() {
    service_->receive(shared_from_this());
  }

  void onChannelOpenRequest(
      const aap_protobuf::service::control::message::ChannelOpenRequest
          &request) override {
    logf("sensor: open request priority %d service %d",
         (int)request.priority(), (int)request.service_id());

    aap_protobuf::service::control::message::ChannelOpenResponse response;
    response.set_status(aap_protobuf::shared::MessageStatus::STATUS_SUCCESS);

    auto promise = aasdk::channel::SendPromise::defer(strand_);
    promise->then([]() { logf("sensor: open response sent"); },
                  [](const aasdk::error::Error &e) {
                    logf("sensor: open response failed: %s", e.what());
                  });
    service_->sendChannelOpenResponse(response, std::move(promise));

    service_->receive(shared_from_this());
  }

  void onSensorStartRequest(
      const aap_protobuf::service::sensorsource::message::SensorRequest
          &request) override {
    logf("sensor: start request type %d period %lld",
         (int)request.type(), (long long)request.min_update_period());

    auto self = shared_from_this();
    const auto type = request.type();

    aap_protobuf::service::sensorsource::message::SensorStartResponseMessage
        response;
    response.set_status(aap_protobuf::shared::MessageStatus::STATUS_SUCCESS);

    auto promise = aasdk::channel::SendPromise::defer(strand_);
    promise->then(
        [self, type]() { self->sendInitialValue(type); },
        [](const aasdk::error::Error &e) {
          logf("sensor: start response failed: %s", e.what());
        });
    service_->sendSensorStartResponse(response, std::move(promise));

    service_->receive(shared_from_this());
  }

  void onChannelError(const aasdk::error::Error &e) override {
    logf("sensor: channel error: %s", e.what());
  }

 private:
  void sendInitialValue(
      aap_protobuf::service::sensorsource::message::SensorType type) {
    aap_protobuf::service::sensorsource::message::SensorBatch batch;

    if (type == aap_protobuf::service::sensorsource::message::
                    SENSOR_DRIVING_STATUS_DATA) {
      batch.add_driving_status_data()->set_status(
          aap_protobuf::service::sensorsource::message::DrivingStatus::
              DRIVE_STATUS_UNRESTRICTED);
      logf("sensor: driving status unrestricted sent");
    } else if (type ==
               aap_protobuf::service::sensorsource::message::
                   SENSOR_NIGHT_MODE) {
      batch.add_night_mode_data()->set_night_mode(false);
      logf("sensor: day mode sent");
    } else {
      return;
    }

    auto promise = aasdk::channel::SendPromise::defer(strand_);
    promise->then([]() {},
                  [](const aasdk::error::Error &e) {
                    logf("sensor: indication failed: %s", e.what());
                  });
    service_->sendSensorEventIndication(batch, std::move(promise));
  }

  boost::asio::io_service::strand &strand_;
  aasdk::channel::sensorsource::ISensorSourceService::Pointer service_;
};

struct AudioFormat {
  int rate;
  int channels;
};

/*
 * ALSA playback queue for one Android Auto audio stream.
 *
 * consume() runs on the asio strand and must return immediately so acks keep
 * flowing to the phone.  Blocking writes to the target's audio buffer therefore
 * happen on a dedicated writer thread, fed through a bounded ring buffer.  If
 * the device falls behind, the oldest audio is dropped instead of stalling the
 * protocol path.
 *
 * Default device is card 1, device 1 (SW MIX PCM).  This is the stock
 * mcasp_card PCM 3 output path used by VGuide BASIC_F/BASIC_R guidance and
 * backed by the same hardware PCM as VoiceTransfer's HFP downlink (card 1,
 * dev 0), so AA media/guidance is on the speaker path included in the stock
 * microphone/ECNR reference.  The SW mixer also lets media and guidance play
 * concurrently on separate subchannels.  Card 0 (mcasp=2) is the RX-only
 * microphone/reference capture port and cannot clock playback; pcmPreferredp
 * points to card 0 dev 1 and is not usable on this unit.
 * AA_AUDIO_DEVICE=card,dev overrides the pair.  AA_AUDIO_DEVICE=preferred is
 * accepted for compatibility but falls back to the known-good card 1/dev 1.
 */
class AudioOutput {
 public:
  AudioOutput(const char *tag, AudioFormat initial)
      : tag_(tag),
        rate_(initial.rate),
        channels_(initial.channels),
        frameBytes_(initial.channels * 2),
        card_(1),
        dev_(1),
        pcm_(nullptr),
        fd_(-1),
        fragBytes_(0),
        openedRate_(0),
        openedChannels_(0),
        formatEpoch_(1),
        openEpoch_(0),
        stop_(false),
        droppedBytes_(0),
        underruns_(0),
        writeErrors_(0) {
    parseDevice();
    thread_ = std::thread([this]() { writerLoop(); });
  }

  ~AudioOutput() { stop(); }

  void stop() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stop_.store(true);
    }
    cv_.notify_all();
    if (thread_.joinable() &&
        thread_.get_id() != std::this_thread::get_id()) {
      thread_.join();
    }
    closePcm();
  }

  void configure(int rate, int channels) {
    if (rate <= 0 || channels <= 0) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (rate == rate_ && channels == channels_) {
      return;
    }
    logf("%s: format %d Hz/%d ch -> %d Hz/%d ch", tag_, rate_, channels_,
         rate, channels);
    rate_ = rate;
    channels_ = channels;
    frameBytes_ = channels * 2;
    head_ = count_ = 0;
    ++formatEpoch_;
    cv_.notify_all();
  }

  void enqueue(const void *data, size_t bytes) {
    if (data == nullptr || bytes == 0) {
      return;
    }

    size_t dropped = 0;
    unsigned long long droppedTotal = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (ring_.empty()) {
        ring_.resize(kRingBytes);
      }
      const size_t fb = frameBytes_ > 0 ? static_cast<size_t>(frameBytes_) : 2;
      size_t usable = bytes - (bytes % fb);
      if (usable == 0) {
        return;
      }
      const uint8_t *src = static_cast<const uint8_t *>(data);

      /* A single packet larger than the ring: keep its newest samples. */
      if (usable > ring_.size()) {
        size_t keep = (ring_.size() / fb) * fb;
        src += usable - keep;
        dropped += usable - keep;
        usable = keep;
      }

      if (count_ + usable > ring_.size()) {
        size_t need = count_ + usable - ring_.size();
        size_t drop = ((need + fb - 1) / fb) * fb;
        if (drop > count_) {
          drop = (count_ / fb) * fb;
        }
        head_ = (head_ + drop) % ring_.size();
        count_ -= drop;
        dropped += drop;
      }

      size_t pos = (head_ + count_) % ring_.size();
      size_t first = std::min(usable, ring_.size() - pos);
      memcpy(ring_.data() + pos, src, first);
      if (usable > first) {
        memcpy(ring_.data(), src + first, usable - first);
      }
      count_ += usable;
      droppedBytes_ += dropped;
      droppedTotal = droppedBytes_;
      cv_.notify_one();
    }

    if (dropped > 0 && (droppedTotal <= 20000 || droppedTotal % 100000 < dropped)) {
      logf("%s: output queue full, dropped %zu bytes (total %llu bytes)",
           tag_, dropped, droppedTotal);
    }
  }

 private:
  static constexpr size_t kRingBytes = 256u << 10; /* ~1.3 s at 48 kHz stereo */

  void parseDevice() {
    const char *env = getenv("AA_AUDIO_DEVICE");
    if (env == nullptr || *env == '\0') {
      return;
    }
    if (strcmp(env, "preferred") == 0) {
      /* QNX's pcmPreferredp aliases card 0 dev 1 (RX-only MCASP2).  Its SW
       * MIX accepts writes but never reaches the speaker/reference path. */
      logf("%s: AA_AUDIO_DEVICE=preferred points to RX-only card 0 dev 1; "
           "using card 1 dev 1", tag_);
      return;
    }
    int card = 0;
    int dev = 0;
    if (sscanf(env, "%d,%d", &card, &dev) == 2 && card >= 0 && dev >= 0) {
      card_ = card;
      dev_ = dev;
    } else {
      logf("%s: bad AA_AUDIO_DEVICE='%s' (expected preferred or card,dev)",
           tag_, env);
    }
  }

  void closePcm() {
    if (pcm_ != nullptr) {
      snd_pcm_plugin_flush(pcm_, SND_PCM_CHANNEL_PLAYBACK);
      snd_pcm_close(pcm_);
      pcm_ = nullptr;
      fd_ = -1;
    }
  }

  bool openPcm(int rate, int channels, int epoch) {
    snd_pcm_t *pcm = nullptr;
    int card = card_;
    int dev = dev_;
    int r = snd_pcm_open(&pcm, card, dev, SND_PCM_OPEN_PLAYBACK);
    if (r < 0) {
      logf("%s: open card=%d dev=%d failed: %s (%d)", tag_, card, dev,
           snd_strerror(r), r);
      return false;
    }

    snd_pcm_plugin_set_disable(pcm, PLUGIN_DISABLE_MMAP);

    snd_pcm_channel_info_t info;
    memset(&info, 0, sizeof(info));
    info.channel = SND_PCM_CHANNEL_PLAYBACK;
    r = snd_pcm_plugin_info(pcm, &info);
    if (r < 0) {
      logf("%s: plugin_info failed: %s (%d)", tag_, snd_strerror(r), r);
      snd_pcm_close(pcm);
      return false;
    }

    const int frameBytes = channels * 2;
    int frag = rate * frameBytes * 20 / 1000;  /* ~20 ms */
    if (info.min_fragment_size > 0 && frag < info.min_fragment_size) {
      frag = info.min_fragment_size;
    }
    if (info.max_fragment_size > 0 && frag > info.max_fragment_size) {
      frag = info.max_fragment_size;
    }
    if (frag < frameBytes) {
      frag = frameBytes;
    }
    frag -= frag % frameBytes;
    if (frag < frameBytes) {
      frag = frameBytes;
    }

    snd_pcm_channel_params_t params;
    memset(&params, 0, sizeof(params));
    params.channel = SND_PCM_CHANNEL_PLAYBACK;
    params.mode = SND_PCM_MODE_BLOCK;
    params.start_mode = SND_PCM_START_FULL;
    params.stop_mode = SND_PCM_STOP_STOP;
    params.format.interleave = 1;
    params.format.format = SND_PCM_SFMT_S16_LE;
    params.format.rate = rate;
    params.format.voices = channels;
    params.buf.block.frag_size = frag;
    params.buf.block.frags_min = 2;
    params.buf.block.frags_max = 4;
    snprintf(params.sw_mixer_subchn_name,
             sizeof(params.sw_mixer_subchn_name), "%s", tag_);

    r = snd_pcm_plugin_params(pcm, &params);
    if (r < 0) {
      logf("%s: params failed: %s (%d) why_failed=%u", tag_, snd_strerror(r),
           r, (unsigned)params.why_failed);
      snd_pcm_close(pcm);
      return false;
    }

    snd_pcm_channel_setup_t setup;
    memset(&setup, 0, sizeof(setup));
    setup.channel = SND_PCM_CHANNEL_PLAYBACK;
    r = snd_pcm_plugin_setup(pcm, &setup);
    if (r < 0) {
      logf("%s: setup failed: %s (%d)", tag_, snd_strerror(r), r);
      snd_pcm_close(pcm);
      return false;
    }

    r = snd_pcm_plugin_prepare(pcm, SND_PCM_CHANNEL_PLAYBACK);
    if (r < 0) {
      logf("%s: prepare failed: %s (%d)", tag_, snd_strerror(r), r);
      snd_pcm_close(pcm);
      return false;
    }

    int fd = snd_pcm_file_descriptor(pcm, SND_PCM_CHANNEL_PLAYBACK);
    if (fd < 0) {
      logf("%s: file_descriptor failed: %s (%d)", tag_, snd_strerror(fd), fd);
      snd_pcm_close(pcm);
      return false;
    }

    pcm_ = pcm;
    fd_ = fd;
    fragBytes_ = setup.buf.block.frag_size > 0 ? setup.buf.block.frag_size
                                               : frag;
    openedRate_ = setup.format.rate > 0 ? setup.format.rate : rate;
    openedChannels_ = setup.format.voices > 0 ? setup.format.voices : channels;
    openEpoch_ = epoch;
    logf("%s: opened card %d dev %d %d Hz %d ch frag %d frags %d",
         tag_, card, dev, openedRate_, openedChannels_, fragBytes_,
         setup.buf.block.frags);
    return true;
  }

  void recoverIfNeeded() {
    if (pcm_ == nullptr) {
      return;
    }
    snd_pcm_channel_status_t status;
    memset(&status, 0, sizeof(status));
    status.channel = SND_PCM_CHANNEL_PLAYBACK;
    int r = snd_pcm_plugin_status(pcm_, &status);
    if (r < 0) {
      return;
    }
    if (status.status == SND_PCM_STATUS_UNDERRUN ||
        status.status == SND_PCM_STATUS_ERROR ||
        status.status == SND_PCM_STATUS_READY) {
      ++underruns_;
      if (underruns_ <= 3 || underruns_ % 100 == 0) {
        logf("%s: underrun/error status %d, preparing (count %llu)", tag_,
             status.status, (unsigned long long)underruns_);
      }
      r = snd_pcm_plugin_prepare(pcm_, SND_PCM_CHANNEL_PLAYBACK);
      if (r < 0) {
        logf("%s: recover prepare failed: %s (%d)", tag_, snd_strerror(r), r);
      }
    }
  }

  bool popLocked(uint8_t *dest, size_t bytes) {
    if (bytes > count_) {
      return false;
    }
    size_t first = std::min(bytes, ring_.size() - head_);
    memcpy(dest, ring_.data() + head_, first);
    if (bytes > first) {
      memcpy(dest + first, ring_.data(), bytes - first);
    }
    head_ = (head_ + bytes) % ring_.size();
    count_ -= bytes;
    return true;
  }

  void writerLoop() {
    std::vector<uint8_t> chunk;
    int fails = 0;

    while (!stop_.load()) {
      int rate;
      int channels;
      int epoch;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait(lock, [this]() { return stop_.load() || count_ > 0; });
        if (stop_.load()) {
          break;
        }
        rate = rate_;
        channels = channels_;
        epoch = formatEpoch_;
      }

      if (pcm_ != nullptr &&
          (epoch != openEpoch_ || rate != openedRate_ ||
           channels != openedChannels_)) {
        closePcm();
      }
      if (pcm_ == nullptr) {
        if (!openPcm(rate, channels, epoch)) {
          ++fails;
          if (fails <= 3 || fails % 100 == 0) {
            logf("%s: retrying playback open (attempt %d)", tag_, fails);
          }
          std::this_thread::sleep_for(std::chrono::milliseconds(100));
          continue;
        }
        fails = 0;
      }

      size_t want = 0;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stop_.load() || count_ == 0) {
          continue;
        }
        if (formatEpoch_ != epoch || rate_ != rate || channels_ != channels) {
          continue;
        }
        const size_t fb = frameBytes_ > 0 ? static_cast<size_t>(frameBytes_) : 2;
        const size_t maxChunk = fragBytes_ > 0
                                    ? static_cast<size_t>(fragBytes_)
                                    : 4096;
        want = std::min(count_, maxChunk);
        want -= want % fb;
        if (want == 0) {
          continue;
        }
        chunk.resize(want);
        popLocked(chunk.data(), want);
      }

      size_t offset = 0;
      int stalls = 0;
      while (offset < want && !stop_.load()) {
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (formatEpoch_ != epoch) {
            offset = want;  /* format changed; discard old chunk */
            break;
          }
        }

        fd_set writeSet;
        FD_ZERO(&writeSet);
        FD_SET(fd_, &writeSet);
        struct timeval tv;
        tv.tv_sec = 0;
        tv.tv_usec = 50000;
        int sel = select(fd_ + 1, nullptr, &writeSet, nullptr, &tv);
        if (sel < 0) {
          if (errno == EINTR) {
            continue;
          }
          logf("%s: select failed errno=%d (%s)", tag_, errno,
               strerror(errno));
          std::this_thread::sleep_for(std::chrono::milliseconds(5));
          continue;
        }
        if (sel == 0) {
          recoverIfNeeded();
          continue;
        }

        errno = 0;
        ssize_t written =
            snd_pcm_plugin_write(pcm_, chunk.data() + offset, want - offset);
        if (written > 0) {
          offset += static_cast<size_t>(written);
          stalls = 0;
          continue;
        }

        int err = errno;
        if (written == 0 || err == EAGAIN || err == EINTR) {
          recoverIfNeeded();
          ++stalls;
          if (stalls == 1 || stalls % 500 == 0) {
            logf("%s: playback buffer full (attempt %d)", tag_, stalls);
          }
          std::this_thread::sleep_for(std::chrono::milliseconds(2));
          continue;
        }

        ++writeErrors_;
        if (writeErrors_ <= 3 || writeErrors_ % 100 == 0) {
          logf("%s: write error %zd errno=%d (%s)", tag_, written, err,
               strerror(err));
        }
        recoverIfNeeded();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
    }
  }

  const char *tag_;
  std::mutex mutex_;
  std::condition_variable cv_;
  std::vector<uint8_t> ring_;
  size_t head_ = 0;
  size_t count_ = 0;
  int rate_;
  int channels_;
  int frameBytes_;

  int card_;
  int dev_;

  snd_pcm_t *pcm_;
  int fd_;
  int fragBytes_;
  int openedRate_;
  int openedChannels_;
  int formatEpoch_;
  int openEpoch_;

  std::atomic<bool> stop_;
  std::thread thread_;

  unsigned long long droppedBytes_;
  unsigned long long underruns_;
  unsigned long long writeErrors_;
};

/*
 * Media/guidance audio sink channel.
 *
 * PCM frames are copied into the AudioOutput queue and acked immediately so
 * the phone's flow control keeps running without being tied to the audio
 * device's write pacing.  The Start indication selects the stream format from
 * the configuration indices advertised in the setup response.
 */
class AudioSink
    : public aasdk::channel::mediasink::audio::IAudioMediaSinkServiceEventHandler,
      public std::enable_shared_from_this<AudioSink> {
 public:
  AudioSink(boost::asio::io_service::strand &strand,
            aasdk::messenger::IMessenger::Pointer messenger,
            aasdk::messenger::ChannelId channelId, const char *tag,
            std::vector<AudioFormat> configs)
      : strand_(strand),
        tag_(tag),
        configs_(std::move(configs)),
        frames_(0),
        bytes_(0),
        sessionId_(0) {
    if (configs_.empty()) {
      configs_.push_back(AudioFormat{48000, 2});
    }
    output_.reset(new AudioOutput(tag_, configs_[0]));
    service_ = std::make_shared<
        aasdk::channel::mediasink::audio::AudioMediaSinkService>(
        strand_, messenger, channelId);
  }

  void start() { service_->receive(shared_from_this()); }

  void stop() {
    if (output_) {
      output_->stop();
    }
  }

  void onChannelOpenRequest(
      const aap_protobuf::service::control::message::ChannelOpenRequest
          &request) override {
    alog("open request priority %d service %d", (int)request.priority(),
         (int)request.service_id());

    aap_protobuf::service::control::message::ChannelOpenResponse response;
    response.set_status(aap_protobuf::shared::MessageStatus::STATUS_SUCCESS);

    auto promise = aasdk::channel::SendPromise::defer(strand_);
    promise->then([this]() { alog("open response sent"); },
                  [this](const aasdk::error::Error &e) {
                    alog("open response failed: %s", e.what());
                  });
    service_->sendChannelOpenResponse(response, std::move(promise));

    service_->receive(shared_from_this());
  }

  void onMediaChannelSetupRequest(
      const aap_protobuf::service::media::shared::message::Setup &request)
      override {
    alog("setup request codec %d", (int)request.type());

    aap_protobuf::service::media::shared::message::Config response;
    response.set_status(
        aap_protobuf::service::media::shared::message::Config::STATUS_READY);
    response.set_max_unacked(10);
    for (size_t i = 0; i < configs_.size(); ++i) {
      response.add_configuration_indices(static_cast<uint32_t>(i));
    }

    auto promise = aasdk::channel::SendPromise::defer(strand_);
    promise->then([this]() { alog("setup response sent (READY)"); },
                  [this](const aasdk::error::Error &e) {
                    alog("setup response failed: %s", e.what());
                  });
    service_->sendChannelSetupResponse(response, std::move(promise));

    service_->receive(shared_from_this());
  }

  void onMediaChannelStartIndication(
      const aap_protobuf::service::media::shared::message::Start &indication)
      override {
    sessionId_ = indication.session_id();
    unsigned index = indication.configuration_index();
    AudioFormat format = configs_[0];
    if (index < configs_.size()) {
      format = configs_[index];
    } else {
      alog("unknown configuration %u, falling back to 0", index);
      index = 0;
    }
    output_->configure(format.rate, format.channels);
    alog("start session %d configuration %u (%d Hz %d ch)", (int)sessionId_,
         index, format.rate, format.channels);
    service_->receive(shared_from_this());
  }

  void onMediaChannelStopIndication(
      const aap_protobuf::service::media::shared::message::Stop &) override {
    alog("stop indication after %d frames", frames_);
    service_->receive(shared_from_this());
  }

  void onMediaWithTimestampIndication(
      aasdk::messenger::Timestamp::ValueType timestamp,
      const aasdk::common::DataConstBuffer &buffer) override {
    (void)timestamp;
    consume(buffer);
  }

  void onMediaIndication(const aasdk::common::DataConstBuffer &buffer)
      override {
    consume(buffer);
  }

  void onChannelError(const aasdk::error::Error &e) override {
    alog("channel error: %s", e.what());
  }

 private:
  void alog(const char *fmt, ...) {
    char buffer[512];
    va_list ap;

    va_start(ap, fmt);
    vsnprintf(buffer, sizeof(buffer), fmt, ap);
    va_end(ap);

    logf("%s: %s", tag_, buffer);
  }

  void consume(const aasdk::common::DataConstBuffer &buffer) {
    ++frames_;
    bytes_ += buffer.size;

    if (verboseLogging() && (frames_ <= 5 || frames_ % 500 == 0)) {
      alog("frame %d size %zu total %llu", frames_, buffer.size,
           (unsigned long long)bytes_);
    }

    output_->enqueue(buffer.cdata, buffer.size);

    aap_protobuf::service::media::source::message::Ack ack;
    ack.set_session_id(sessionId_);
    ack.set_ack((uint32_t)frames_);

    auto promise = aasdk::channel::SendPromise::defer(strand_);
    promise->then([]() {},
                  [this](const aasdk::error::Error &e) {
                    alog("ack failed: %s", e.what());
                  });
    service_->sendMediaAckIndication(ack, std::move(promise));

    service_->receive(shared_from_this());
  }

  boost::asio::io_service::strand &strand_;
  const char *tag_;
  std::vector<AudioFormat> configs_;
  std::unique_ptr<AudioOutput> output_;
  aasdk::channel::mediasink::audio::IAudioMediaSinkService::Pointer service_;
  int frames_;
  uint64_t bytes_;
  int32_t sessionId_;
};

/*
 * One connected phone.
 *
 * Owns the whole protocol stack for the session and implements the control
 * channel event handler.  aasdk calls the handler on the control strand;
 * every handler re-arms ControlServiceChannel::receive() before it returns,
 * which is what keeps the receive pipeline running.
 */
class Session : public aasdk::channel::control::IControlServiceChannelEventHandler,
                public std::enable_shared_from_this<Session> {
 public:
  Session(aasdk::usb::IUSBWrapper &usbWrapper, boost::asio::io_service &ioService,
          std::shared_ptr<AcuaTouchSource> touchService,
          std::shared_ptr<SoundVoiceIn> voiceIn,
          std::shared_ptr<ConnectionState> connection)
      : usbWrapper_(usbWrapper),
        ioService_(ioService),
        touchService_(std::move(touchService)),
        voiceIn_(std::move(voiceIn)),
        connection_(std::move(connection)),
        controlStrand_(ioService),
        sensorStrand_(ioService),
        videoStrand_(ioService),
        audioStrand_(ioService),
        guidanceStrand_(ioService),
        inputStrand_(ioService),
        microphoneStrand_(ioService),
        playbackStrand_(ioService),
        pingTimer_(ioService),
        handshakeRounds_(0) {
  }

  ~Session() { stopInput(); }

  void stopInput() {
    if (touchAttached_ && touchService_) {
      touchService_->detach();
      /*
       * Flush touch reports already posted to the input strand before the
       * session is retired, so none of them reference stale strand/input
       * state after teardown.
       */
      std::mutex m;
      std::condition_variable cv;
      bool done = false;
      inputStrand_.post([&m, &cv, &done]() {
        {
          std::lock_guard<std::mutex> lock(m);
          done = true;
        }
        cv.notify_all();
      });
      std::unique_lock<std::mutex> lock(m);
      cv.wait(lock, [&done]() { return done; });
      touchAttached_ = false;
    }
  }

  /* Called on the main thread before the UI/touch teardown is posted. */
  void beginShutdown() {
    stopping_.store(true);
    stopInput();
  }

  /* Suspend only the projected UI: the USB/control session stays alive so
   * the phone can later request projected focus again without replugging. */
  void suspendProjectionUi() {
    if (!touchAttached_) {
      logf("session: projection suspended; native UI already active");
      return;
    }
    stopInput();
    logf("session: projection suspended; native UI and touch restored");
  }

  bool attachTouch() {
    if (touchCommands_ || !touchService_ || !inputSource_) {
      return false;
    }
    touchService_->attach(inputStrand_, inputSource_);
    touchAttached_ = true;
    return true;
  }

  void resumeProjectionUi() {
    if (touchCommands_) {
      logf("session: projection resumed (touch command mode)");
      return;
    }
    if (!touchAttached_ && attachTouch()) {
      logf("session: projection resumed; retaking touch");
    }
  }

  /* Ask the still-connected phone to return from native UI to projection. */
  void requestProjectedFocus() {
    auto self = shared_from_this();
    videoStrand_.post([self]() {
      if (self->videoSink_) {
        self->videoSink_->requestProjectedFocus();
      }
    });
  }

  /* Ask the still-connected phone to hand focus back to the stock UI. */
  void requestNativeFocus() {
    auto self = shared_from_this();
    videoStrand_.post([self]() {
      if (self->videoSink_) {
        self->videoSink_->requestNativeFocus();
      }
    });
  }

  /* Stop video, audio, timers and USB transfers on the asio thread. */
  void shutdownIo() {
    std::mutex m;
    std::condition_variable cv;
    bool done = false;
    ioService_.post([this, &m, &cv, &done]() {
      doShutdownIo();
      {
        std::lock_guard<std::mutex> lock(m);
        done = true;
      }
      cv.notify_all();
    });
    std::unique_lock<std::mutex> lock(m);
    cv.wait(lock, [&done]() { return done; });
  }

  /* Build the stack on top of an already-resolved AOAP device handle. */
  bool start(aasdk::usb::DeviceHandle handle) {
    logf("AOAP device resolved; bringing up transport");

    try {
      libusb_device *device = usbWrapper_.getDevice(handle);
      if (device == nullptr) {
        throw std::runtime_error("libusb_get_device returned null");
      }

      /*
       * AOAPDevice keeps a raw pointer into the config descriptor for the
       * lifetime of the session (it is dereferenced again in ~AOAPDevice),
       * so we hold the descriptor here instead of letting it be freed as
       * AOAPDevice::create() does.
       */
      if (usbWrapper_.getConfigDescriptor(device, 0, configDescriptor_) != 0 ||
          configDescriptor_ == nullptr) {
        throw std::runtime_error("cannot read config descriptor");
      }

      if (configDescriptor_->bNumInterfaces == 0 ||
          configDescriptor_->interface[0].num_altsetting == 0) {
        throw std::runtime_error("config descriptor has no interface 0");
      }

      const libusb_interface_descriptor *descriptor =
          &configDescriptor_->interface[0].altsetting[0];

      logf("interface %u class 0x%02x endpoints %u",
           (unsigned)descriptor->bInterfaceNumber,
           (unsigned)descriptor->bInterfaceClass,
           (unsigned)descriptor->bNumEndpoints);

      if (descriptor->bNumEndpoints < 2) {
        throw std::runtime_error("interface 0 has fewer than 2 endpoints");
      }

      for (unsigned i = 0; i < descriptor->bNumEndpoints; ++i) {
        logf("  ep 0x%02x attr 0x%02x mps %u",
             (unsigned)descriptor->endpoint[i].bEndpointAddress,
             (unsigned)descriptor->endpoint[i].bmAttributes,
             (unsigned)descriptor->endpoint[i].wMaxPacketSize);
      }

      int result = usbWrapper_.claimInterface(handle, descriptor->bInterfaceNumber);
      if (result != 0) {
        throw std::runtime_error("claim interface failed: " +
                                 std::to_string(result));
      }

      aoapDevice_ = std::make_shared<aasdk::usb::AOAPDevice>(
          usbWrapper_, ioService_, handle, descriptor);

      transport_ = std::make_shared<aasdk::transport::USBTransport>(
          ioService_, aoapDevice_);

      auto sslWrapper = std::make_shared<aasdk::transport::SSLWrapper>();
      cryptor_ = std::make_shared<aasdk::messenger::Cryptor>(sslWrapper);
      cryptor_->init();
      logf("TLS context ready (certificate + key loaded)");

      auto inStream = std::make_shared<aasdk::messenger::MessageInStream>(
          ioService_, transport_, cryptor_);
      auto outStream = std::make_shared<aasdk::messenger::MessageOutStream>(
          ioService_, transport_, cryptor_);

      messenger_ = std::make_shared<aasdk::messenger::Messenger>(
          ioService_, inStream, outStream);

      controlChannel_ =
          std::make_shared<aasdk::channel::control::ControlServiceChannel>(
              controlStrand_, messenger_);

      sensorSource_ = std::make_shared<SensorSource>(sensorStrand_, messenger_);
      videoSink_ = std::make_shared<VideoSink>(videoStrand_, messenger_,
                                              connection_);
      audioSink_ = std::make_shared<AudioSink>(
          audioStrand_, messenger_,
          aasdk::messenger::ChannelId::MEDIA_SINK_MEDIA_AUDIO, "audio",
          std::vector<AudioFormat>{{48000, 2}});
      guidanceSink_ = std::make_shared<AudioSink>(
          guidanceStrand_, messenger_,
          aasdk::messenger::ChannelId::MEDIA_SINK_GUIDANCE_AUDIO, "guidance",
          std::vector<AudioFormat>{{16000, 1}, {48000, 1}});
      inputSource_ = std::make_shared<InputSource>(inputStrand_, messenger_);
      if (getenv("AA_TOUCH_CMD") != nullptr) {
        touchCommands_ = std::make_shared<TouchCommandFile>(
            inputStrand_, ioService_, inputSource_);
      }
      microphoneSource_ = std::make_shared<MicrophoneSource>(
          ioService_, microphoneStrand_, messenger_, voiceIn_);
      mediaPlayback_ =
          std::make_shared<MediaPlayback>(playbackStrand_, messenger_);
    } catch (const std::exception &e) {
      logf("session setup failed: %s", e.what());
      return false;
    }

    controlChannel_->receive(shared_from_this());
    sendVersionRequest();
    return true;
  }

  /* ---- control channel event handler ---- */

  void onVersionResponse(uint16_t majorCode, uint16_t minorCode,
                         aap_protobuf::shared::MessageStatus status) override {
    /* aasdk hands us the raw little-endian halves of the big-endian
     * response, so 1.7 arrives as 256/1792.  Swap for the log only. */
    logf("version response %u.%u status %d",
         (unsigned)((majorCode >> 8) | (majorCode << 8)),
         (unsigned)((minorCode >> 8) | (minorCode << 8)), (int)status);

    if (status == aap_protobuf::shared::MessageStatus::STATUS_SUCCESS) {
      try {
        bool complete = cryptor_->doHandshake();
        logf("TLS: doHandshake -> %d (0 = wants peer data)",
             (int)complete);

        auto clientHello = cryptor_->readHandshakeBuffer();
        logf("TLS: client hello %zu bytes", clientHello.size());
        sendHandshake(std::move(clientHello));
      } catch (const std::exception &e) {
        logf("TLS: handshake start failed: %s", e.what());
      }
    } else {
      logf("phone rejected our protocol version");
    }

    controlChannel_->receive(shared_from_this());
  }

  void onHandshake(const aasdk::common::DataConstBuffer &payload) override {
    ++handshakeRounds_;
    logf("TLS: peer handshake data %zu bytes (round %d)", payload.size,
         handshakeRounds_);

    try {
      cryptor_->writeHandshakeBuffer(payload);
      bool complete = cryptor_->doHandshake();
      logf("TLS: doHandshake -> %d", (int)complete);

      if (complete) {
        aap_protobuf::service::control::message::AuthResponse auth;
        auth.set_status(aap_protobuf::shared::MessageStatus::STATUS_SUCCESS);

        auto promise = aasdk::channel::SendPromise::defer(controlStrand_);
        promise->then(
            [this]() { logf("auth complete sent; TLS session active"); },
            [](const aasdk::error::Error &e) {
              logf("auth complete failed: %s", e.what());
            });
        controlChannel_->sendAuthComplete(auth, std::move(promise));
      } else {
        auto reply = cryptor_->readHandshakeBuffer();
        logf("TLS: handshake reply %zu bytes", reply.size());
        sendHandshake(std::move(reply));
      }
    } catch (const std::exception &e) {
      logf("TLS: handshake failed: %s", e.what());
    }

    controlChannel_->receive(shared_from_this());
  }

  void onServiceDiscoveryRequest(
      const aap_protobuf::service::control::message::ServiceDiscoveryRequest
          &request) override {
    logf("service discovery request: label='%s' device='%s'",
         request.has_label_text() ? request.label_text().c_str() : "",
         request.has_device_name() ? request.device_name().c_str() : "");

    if (request.has_phone_info()) {
      const auto &info = request.phone_info();
      logf("  phone instance_id='%s' lifetime_id='%s'",
           info.has_instance_id() ? info.instance_id().c_str() : "",
           info.has_connectivity_lifetime_id()
               ? info.connectivity_lifetime_id().c_str()
               : "");
    }

    aap_protobuf::service::control::message::ServiceDiscoveryResponse response;

    auto *headUnit = response.mutable_headunit_info();
    headUnit->set_make("Panasonic");
    headUnit->set_model("13TDANNA-DA11");
    headUnit->set_year("2013");
    headUnit->set_vehicle_id("13TDANNA-DA11");
    headUnit->set_head_unit_make("Panasonic");
    headUnit->set_head_unit_model("Entune");
    headUnit->set_head_unit_software_build("1");
    headUnit->set_head_unit_software_version("1.0");

    response.set_display_name("Entune");
    response.set_driver_position(
        aap_protobuf::service::control::message::DRIVER_POSITION_LEFT);
    response.set_probe_for_support(false);

    auto *ping = response.mutable_connection_configuration()
                     ->mutable_ping_configuration();
    ping->set_timeout_ms(5000);
    ping->set_interval_ms(1000);
    ping->set_high_latency_threshold_ms(3000);
    ping->set_tracked_ping_count(5);

    /* Ascending channel id order: the phone validates the list. */
    addSensorChannel(response);
    addVideoChannel(response);
    addAudioChannel(response);
    addGuidanceChannel(response);
    addInputChannel(response);
    addMicrophoneChannel(response);
    addMediaPlaybackChannel(response);

    /*
     * Diagnostic: AA_SDP_FILE=<path> replaces the built response with a
     * raw serialized ServiceDiscoveryResponse, e.g. a DHU capture.  Used
     * to tell "our SDP is wrong" apart from "the phone is stuck".
     */
    if (const char *sdpFile = getenv("AA_SDP_FILE")) {
      FILE *f = fopen(sdpFile, "rb");
      if (f != nullptr) {
        std::string raw;
        char buf[512];
        size_t n;
        while ((n = fread(buf, 1, sizeof buf, f)) > 0) {
          raw.append(buf, n);
        }
        fclose(f);
        aap_protobuf::service::control::message::ServiceDiscoveryResponse
            replacement;
        if (replacement.ParseFromString(raw)) {
          response = replacement;
          logf("SDP overridden from %s (%zu bytes)", sdpFile, raw.size());
        } else {
          logf("SDP override parse failed: %s", sdpFile);
        }
      } else {
        logf("SDP override open failed: %s", sdpFile);
      }
    }

    logf("replying with %d channels", response.channels_size());

    /* Offline cross-check against the Desktop Head Unit reference.  Only
     * do the disk write/hex formatting when explicitly debugging. */
    if (verboseLogging() || getenv("AA_DUMP_SDP") != nullptr) {
      std::string serialized;
      if (response.SerializeToString(&serialized)) {
        FILE *f = fopen("/map/sd.bin", "wb");
        if (f != nullptr) {
          fwrite(serialized.data(), 1, serialized.size(), f);
          fclose(f);
          logf("service discovery response dumped: %zu bytes",
               serialized.size());
        }

        std::string hex;
        hex.reserve(serialized.size() * 2);
        static const char kDigits[] = "0123456789abcdef";
        for (unsigned char c : serialized) {
          hex.push_back(kDigits[c >> 4]);
          hex.push_back(kDigits[c & 0x0f]);
        }
        vlogf("sdp hex: %s", hex.c_str());
      }
    }

    auto promise = aasdk::channel::SendPromise::defer(controlStrand_);
    promise->then(
        [this]() {
          logf("service discovery response sent; arming service channels");
          /*
           * The phone opens the channels it wants (ChannelOpenRequest) and
           * the head unit only answers (ChannelOpenResponse).  Every sink
           * must therefore have receive() armed as soon as the response is
           * out, otherwise the requests sit unread in the messenger queue.
           */
          openServiceChannels("service discovery");
          startPingTimer();
        },
        [](const aasdk::error::Error &e) {
          logf("service discovery response failed: %s", e.what());
        });
    controlChannel_->sendServiceDiscoveryResponse(response, std::move(promise));

    controlChannel_->receive(shared_from_this());
  }

  void onAudioFocusRequest(
      const aap_protobuf::service::control::message::AudioFocusRequest &request)
      override {
    logf("audio focus request type %d", (int)request.audio_focus_type());

    /*
     * The phone will not open any media channels until it has an answer.
     * RELEASE means "I stopped playing", so the head unit reports LOSS;
     * every other request is a gain, which is granted unconditionally.
     */
    aap_protobuf::service::control::message::AudioFocusNotification response;
    response.set_focus_state(
        request.audio_focus_type() ==
                aap_protobuf::service::control::message::AUDIO_FOCUS_RELEASE
            ? aap_protobuf::service::control::message::AUDIO_FOCUS_STATE_LOSS
            : aap_protobuf::service::control::message::AUDIO_FOCUS_STATE_GAIN);
    /*
     * The DHU sends "10 00" (unsolicited = false) explicitly.  proto2
     * omits default-valued optionals, so set it to keep the wire form
     * byte-identical to the reference.
     */
    response.set_unsolicited(false);

    auto promise = aasdk::channel::SendPromise::defer(controlStrand_);
    promise->then(
        []() { logf("audio focus response sent"); },
        [](const aasdk::error::Error &e) {
          logf("audio focus response failed: %s", e.what());
        });
    controlChannel_->sendAudioFocusResponse(response, std::move(promise));

    controlChannel_->receive(shared_from_this());
  }

  void onByeByeRequest(
      const aap_protobuf::service::control::message::ByeByeRequest &request)
      override {
    logf("phone sent bye-bye (reason %d)", (int)request.reason());

    aap_protobuf::service::control::message::ByeByeResponse response;
    auto self = shared_from_this();
    auto promise = aasdk::channel::SendPromise::defer(controlStrand_);
    promise->then(
        [this, self]() {
          logf("bye-bye response sent");
          if (!stopping_.load() && connection_) {
            connection_->notifyDisconnected("phone bye-bye");
          }
        },
        [this, self](const aasdk::error::Error &e) {
          logf("bye-bye response failed: %s", e.what());
          if (!stopping_.load() && connection_) {
            connection_->notifyDisconnected("phone bye-bye");
          }
        });
    controlChannel_->sendShutdownResponse(response, std::move(promise));
  }

  void onByeByeResponse(
      const aap_protobuf::service::control::message::ByeByeResponse &response)
      override {
    logf("phone acknowledged bye-bye");
    controlChannel_->receive(shared_from_this());
  }

  void onBatteryStatusNotification(
      const aap_protobuf::service::control::message::
          BatteryStatusNotification &notification) override {
    logf("battery status %d%%", (int)notification.battery_level());
    controlChannel_->receive(shared_from_this());
  }

  void onNavigationFocusRequest(
      const aap_protobuf::service::control::message::NavFocusRequestNotification
          &request) override {
    logf("navigation focus request %d", (int)request.focus_type());
    controlChannel_->receive(shared_from_this());
  }

  void onVoiceSessionRequest(
      const aap_protobuf::service::control::message::VoiceSessionNotification
          &request) override {
    logf("voice session notification %d", (int)request.status());
    controlChannel_->receive(shared_from_this());
  }

  void onPingRequest(
      const aap_protobuf::service::control::message::PingRequest &request)
      override {
    logf("ping request %lld", (long long)request.timestamp());

    /* The phone aborts the session if its pings go unanswered. */
    aap_protobuf::service::control::message::PingResponse response;
    response.set_timestamp(request.timestamp());

    auto promise = aasdk::channel::SendPromise::defer(controlStrand_);
    promise->then([]() {},
                  [](const aasdk::error::Error &e) {
                    logf("ping response failed: %s", e.what());
                  });
    controlChannel_->sendPingResponse(response, std::move(promise));

    controlChannel_->receive(shared_from_this());
  }

  void onPingResponse(
      const aap_protobuf::service::control::message::PingResponse &response)
      override {
    vlogf("ping response %lld", (long long)response.timestamp());
    controlChannel_->receive(shared_from_this());
  }

  void onChannelError(const aasdk::error::Error &e) override {
    logf("control channel error: %s", e.what());
    if (!stopping_.load() && connection_) {
      connection_->notifyDisconnected("control channel error");
    }
  }

 private:
  static void addSensorChannel(
      aap_protobuf::service::control::message::ServiceDiscoveryResponse
          &response) {
    auto *channel = response.add_channels();
    channel->set_id(
        static_cast<int32_t>(aasdk::messenger::ChannelId::SENSOR));

    auto *sensor = channel->mutable_sensor_source_service();
    sensor->add_sensors()->set_sensor_type(
        aap_protobuf::service::sensorsource::message::SENSOR_DRIVING_STATUS_DATA);
    sensor->add_sensors()->set_sensor_type(
        aap_protobuf::service::sensorsource::message::SENSOR_NIGHT_MODE);
  }

  static void addAudioChannel(
      aap_protobuf::service::control::message::ServiceDiscoveryResponse
          &response) {
    auto *channel = response.add_channels();
    channel->set_id(static_cast<int32_t>(
        aasdk::messenger::ChannelId::MEDIA_SINK_MEDIA_AUDIO));

    auto *sink = channel->mutable_media_sink_service();
    sink->set_available_type(
        aap_protobuf::service::media::shared::message::MEDIA_CODEC_AUDIO_PCM);
    sink->set_audio_type(
        aap_protobuf::service::media::sink::message::AUDIO_STREAM_MEDIA);

    auto *audio = sink->add_audio_configs();
    audio->set_sampling_rate(48000);
    audio->set_number_of_bits(16);
    audio->set_number_of_channels(2);
  }

  static void addGuidanceChannel(
      aap_protobuf::service::control::message::ServiceDiscoveryResponse
          &response) {
    auto *channel = response.add_channels();
    channel->set_id(static_cast<int32_t>(
        aasdk::messenger::ChannelId::MEDIA_SINK_GUIDANCE_AUDIO));

    auto *sink = channel->mutable_media_sink_service();
    sink->set_available_type(
        aap_protobuf::service::media::shared::message::MEDIA_CODEC_AUDIO_PCM);
    sink->set_audio_type(
        aap_protobuf::service::media::sink::message::AUDIO_STREAM_GUIDANCE);

    auto *audio = sink->add_audio_configs();
    audio->set_sampling_rate(16000);
    audio->set_number_of_bits(16);
    audio->set_number_of_channels(1);

    auto *audio48 = sink->add_audio_configs();
    audio48->set_sampling_rate(48000);
    audio48->set_number_of_bits(16);
    audio48->set_number_of_channels(1);
  }

  static void addVideoChannel(
      aap_protobuf::service::control::message::ServiceDiscoveryResponse
          &response) {
    auto *channel = response.add_channels();
    channel->set_id(
        static_cast<int32_t>(aasdk::messenger::ChannelId::MEDIA_SINK_VIDEO));

    /*
     * Mirror the Desktop Head Unit's main-display video channel.  The
     * DHU leaves MediaSinkService.available_type unset and describes the
     * codec in VideoConfiguration.video_codec_type instead; it also sends
     * the full geometry (margins, viewing distance, aspect ratio) and a
     * ui_config.  A channel carrying only resolution/frame_rate/density
     * is accepted into the SDP but the phone never starts projection on
     * it.
     */
    auto *sink = channel->mutable_media_sink_service();

    auto *video = sink->add_video_configs();
    video->set_codec_resolution(
        aap_protobuf::service::media::sink::message::VIDEO_800x480);
    video->set_frame_rate(
        aap_protobuf::service::media::sink::message::VIDEO_FPS_30);
    video->set_width_margin(0);
    video->set_height_margin(0);
    video->set_density(kDensity);
    video->set_viewing_distance(500);
    video->set_pixel_aspect_ratio_e4(10000);
    video->set_real_density(kDensity);
    video->set_video_codec_type(
        aap_protobuf::service::media::shared::message::MEDIA_CODEC_VIDEO_H264_BP);

    auto *ui = video->mutable_ui_config();
    ui->mutable_margins();  /* top/bottom/left/right all zero */
    ui->set_ui_theme(
        aap_protobuf::service::media::shared::message::UI_THEME_AUTOMATIC);

    sink->set_display_id(0);
    sink->set_display_type(
        aap_protobuf::service::media::sink::message::DISPLAY_TYPE_MAIN);
  }

  static void addInputChannel(
      aap_protobuf::service::control::message::ServiceDiscoveryResponse
          &response) {
    auto *channel = response.add_channels();
    channel->set_id(
        static_cast<int32_t>(aasdk::messenger::ChannelId::INPUT_SOURCE));

    auto *input = channel->mutable_input_source_service();

    /*
     * Android key codes the head unit can handle.  The phone only sends
     * keys from this list, so it must cover everything the UI needs:
     * home, back, the d-pad, search, and the media transport keys.
     */
    static const int32_t kKeycodes[] = {
        3,  4,  19, 20, 21, 22, 23, 84, 85, 87, 88,
        65536, 65537, 65538, 65539, 65540, 65541, 65542, 65543};
    for (int32_t code : kKeycodes) {
      input->add_keycodes_supported(code);
    }

    auto *touch = input->add_touchscreen();
    touch->set_width(kDisplayWidth);
    touch->set_height(kDisplayHeight);
    touch->set_type(
        aap_protobuf::service::inputsource::message::CAPACITIVE);
    touch->set_is_secondary(false);

    /*
     * The input source must name the display it drives.  The DHU sets
     * display_id on both the video and the input channel; without the
     * pairing the phone has no touch surface for the projection and
     * never opens the media channels.
     */
    input->set_display_id(0);
  }

  /*
   * Microphone source (ChannelId::MEDIA_SOURCE_MICROPHONE).
   *
   * Not optional: the phone refuses to begin projection when the head
   * unit advertises no microphone.  16 kHz mono PCM is what the phone
   * asks for by default.
   */
  static void addMicrophoneChannel(
      aap_protobuf::service::control::message::ServiceDiscoveryResponse
          &response) {
    auto *channel = response.add_channels();
    channel->set_id(static_cast<int32_t>(
        aasdk::messenger::ChannelId::MEDIA_SOURCE_MICROPHONE));

    auto *mic = channel->mutable_media_source_service();
    mic->set_available_type(
        aap_protobuf::service::media::shared::message::MEDIA_CODEC_AUDIO_PCM);

    auto *config = mic->mutable_audio_config();
    config->set_sampling_rate(16000);
    config->set_number_of_bits(16);
    config->set_number_of_channels(1);
  }

  /*
   * Media playback status (ChannelId::MEDIA_PLAYBACK_STATUS).
   *
   * Also required before projection starts.  The service message is
   * empty; the channel exists so the phone can publish metadata.
   */
  static void addMediaPlaybackChannel(
      aap_protobuf::service::control::message::ServiceDiscoveryResponse
          &response) {
    auto *channel = response.add_channels();
    channel->set_id(static_cast<int32_t>(
        aasdk::messenger::ChannelId::MEDIA_PLAYBACK_STATUS));
    channel->mutable_media_playback_service();
  }

  void openServiceChannels(const char *reason) {
    if (channelsOpened_) {
      return;
    }
    channelsOpened_ = true;
    logf("opening service channels (%s)", reason);
    sensorSource_->start();
    videoSink_->start();
    audioSink_->start();
    guidanceSink_->start();
    inputSource_->start();
    if (touchCommands_) {
      touchCommands_->start();
    } else {
      attachTouch();
    }
    microphoneSource_->start();
    mediaPlayback_->start();
  }

  /*
   * The DHU pings the phone once per second for the whole session (43
   * PingRequests in the reference capture).  The phone answers each one
   * with a PingResponse.  We mirror that cadence: it keeps the phone's
   * connection-health monitor happy and gives us a liveness signal even
   * when no video is flowing.
   */
  void startPingTimer() {
    if (pingRunning_) {
      return;
    }
    pingRunning_ = true;
    schedulePing();
  }

  void schedulePing() {
    pingTimer_.expires_from_now(boost::posix_time::seconds(1));
    pingTimer_.async_wait(controlStrand_.wrap(
        [this, self = shared_from_this()](const boost::system::error_code &ec) {
          if (ec) {
            return;
          }
          sendPing();
          schedulePing();
        }));
  }

  void sendPing() {
    aap_protobuf::service::control::message::PingRequest request;
    request.set_timestamp(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
    request.set_bug_report(false);

    auto promise = aasdk::channel::SendPromise::defer(controlStrand_);
    promise->then([]() {},
                  [](const aasdk::error::Error &e) {
                    logf("ping request failed: %s", e.what());
                  });
    controlChannel_->sendPingRequest(request, std::move(promise));
  }

  void sendVersionRequest() {
    auto promise = aasdk::channel::SendPromise::defer(controlStrand_);
    promise->then(
        [this]() { logf("version request sent"); },
        [](const aasdk::error::Error &e) {
          logf("version request failed: %s", e.what());
        });
    controlChannel_->sendVersionRequest(std::move(promise));
  }

  void sendHandshake(aasdk::common::Data buffer) {
    auto promise = aasdk::channel::SendPromise::defer(controlStrand_);
    promise->then(
        []() { logf("TLS: handshake message sent"); },
        [](const aasdk::error::Error &e) {
          logf("TLS: handshake send failed: %s", e.what());
        });
    controlChannel_->sendHandshake(std::move(buffer), std::move(promise));
  }

  void doShutdownIo() {
    if (pingRunning_) {
      pingTimer_.cancel();
      pingRunning_ = false;
    }
    if (touchCommands_) {
      touchCommands_->stop();
    }
    if (videoSink_) {
      videoSink_->stop();
    }
    if (audioSink_) {
      audioSink_->stop();
    }
    if (guidanceSink_) {
      guidanceSink_->stop();
    }
    if (microphoneSource_) {
      microphoneSource_->stop();
    }
    if (transport_) {
      transport_->stop();
    }
    if (messenger_) {
      messenger_->stop();
    }
  }

  aasdk::usb::IUSBWrapper &usbWrapper_;
  boost::asio::io_service &ioService_;
  std::shared_ptr<AcuaTouchSource> touchService_;
  std::shared_ptr<SoundVoiceIn> voiceIn_;
  std::shared_ptr<ConnectionState> connection_;
  std::atomic<bool> stopping_{false};
  bool touchAttached_ = false;
  boost::asio::io_service::strand controlStrand_;
  boost::asio::io_service::strand sensorStrand_;
  boost::asio::io_service::strand videoStrand_;
  boost::asio::io_service::strand audioStrand_;
  boost::asio::io_service::strand guidanceStrand_;
  boost::asio::io_service::strand inputStrand_;
  boost::asio::io_service::strand microphoneStrand_;
  boost::asio::io_service::strand playbackStrand_;

  /* Kept alive for as long as aoapDevice_ points into it. */
  aasdk::usb::ConfigDescriptorHandle configDescriptor_;
  aasdk::usb::IAOAPDevice::Pointer aoapDevice_;
  aasdk::transport::ITransport::Pointer transport_;
  aasdk::messenger::ICryptor::Pointer cryptor_;
  aasdk::messenger::IMessenger::Pointer messenger_;
  aasdk::channel::control::IControlServiceChannel::Pointer controlChannel_;

  std::shared_ptr<SensorSource> sensorSource_;
  std::shared_ptr<VideoSink> videoSink_;
  std::shared_ptr<AudioSink> audioSink_;
  std::shared_ptr<AudioSink> guidanceSink_;
  std::shared_ptr<InputSource> inputSource_;
  std::shared_ptr<TouchCommandFile> touchCommands_;
  std::shared_ptr<MicrophoneSource> microphoneSource_;
  std::shared_ptr<MediaPlayback> mediaPlayback_;

  boost::asio::deadline_timer pingTimer_;
  bool pingRunning_ = false;

  int handshakeRounds_;
  bool channelsOpened_ = false;
};

/*
 * Routes HOME button presses to the active Android Auto session.
 *
 * Single press while projecting: request native focus (window hides,
 * native touch returns, USB session stays alive).
 * Double press within 500 ms: request projected focus (re-entry).
 * Single press while already native: ignored here; the stock UI still
 * receives the same HOME event independently.
 */
class HomeKeyController {
 public:
  void setSession(const std::shared_ptr<Session> &session) {
    std::lock_guard<std::mutex> lock(mutex_);
    session_ = session;
  }

  void setProjecting(bool projecting) {
    std::lock_guard<std::mutex> lock(mutex_);
    projecting_ = projecting;
  }

  void onHomePress() {
    const auto window = std::chrono::milliseconds(500);
    std::shared_ptr<Session> session;
    bool doublePress = false;
    bool projecting = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto now = std::chrono::steady_clock::now();
      if (haveLastPress_ && now - lastPress_ <= window) {
        doublePress = true;
        haveLastPress_ = false;
      } else {
        haveLastPress_ = true;
        lastPress_ = now;
      }
      session = session_.lock();
      projecting = projecting_;
    }

    if (doublePress) {
      if (session) {
        logf("keys: HOME double press -> requesting projected focus");
        session->requestProjectedFocus();
      } else {
        logf("keys: HOME double press with no active Android Auto session");
      }
      return;
    }

    if (projecting && session) {
      logf("keys: HOME press -> requesting native focus");
      session->requestNativeFocus();
    } else {
      logf("keys: HOME press ignored (native UI already active)");
    }
  }

 private:
  std::mutex mutex_;
  std::weak_ptr<Session> session_;
  bool projecting_ = false;
  bool haveLastPress_ = false;
  std::chrono::steady_clock::time_point lastPress_;
};

/*
 * `aa-app reset` drops a phone that is stuck in accessory mode.
 *
 * When a previous session is killed, the phone can stay enumerated as
 * 18d1:2d00 with its Android Auto stack already torn down.  Opening that
 * device yields USBD_STATUS_DEV_NOANSWER on every transfer and the phone
 * never returns to normal mode on its own.  A USB reset makes it
 * re-enumerate as 18d1:4ee1 so the accessory query chain can run again.
 */
static int resetStaleAccessory() {
  libusb_context *context = nullptr;
  if (libusb_init(&context) != 0) {
    return 1;
  }

  libusb_device **list = nullptr;
  ssize_t count = libusb_get_device_list(context, &list);
  int reset = 0;

  for (ssize_t i = 0; i < count; ++i) {
    libusb_device_descriptor desc;
    if (libusb_get_device_descriptor(list[i], &desc) != 0) {
      continue;
    }
    if (desc.idVendor != 0x18d1 ||
        (desc.idProduct != 0x2d00 && desc.idProduct != 0x2d01)) {
      continue;
    }

    libusb_device_handle *handle = nullptr;
    if (libusb_open(list[i], &handle) != 0) {
      logf("reset: cannot open %04x:%04x", desc.idVendor, desc.idProduct);
      continue;
    }
    logf("reset: %04x:%04x -> %d", desc.idVendor, desc.idProduct,
         libusb_reset_device(handle));
    libusb_close(handle);
    ++reset;
  }

  if (list != nullptr) {
    libusb_free_device_list(list, 1);
  }
  libusb_exit(context);

  logf("reset: %d accessory device(s)", reset);
  return reset == 0 ? 2 : 0;
}

/*
 * Tracks the active session's USB device so a physical unplug (the libusb
 * DEVICE_LEFT hotplug event, delivered on the libusbdi event thread) can
 * promptly tear the session down and restore the native UI.
 */
struct HotplugBridge {
  std::mutex mutex;
  libusb_device *activeDevice = nullptr;
  std::shared_ptr<ConnectionState> activeConnection;
};

static HotplugBridge g_hotplug;

static int onHotplugLeft(libusb_context *, libusb_device *device,
                         libusb_hotplug_event event, void *) {
  if (event != LIBUSB_HOTPLUG_EVENT_DEVICE_LEFT) {
    return 0;
  }
  std::shared_ptr<ConnectionState> connection;
  {
    std::lock_guard<std::mutex> lock(g_hotplug.mutex);
    if (g_hotplug.activeDevice == device) {
      connection = g_hotplug.activeConnection;
      g_hotplug.activeDevice = nullptr;
      g_hotplug.activeConnection.reset();
    }
  }
  if (connection) {
    logf("usb: active phone disconnected");
    connection->notifyDisconnected("USB device removed");
  }
  return 0;
}

struct HubDelivery {
  std::mutex mutex;
  std::condition_variable cv;
  aasdk::usb::DeviceHandle handle;
  bool haveHandle = false;
  bool aborted = false;
  std::string error;
};

struct RetiredSession {
  std::shared_ptr<Session> session;
  std::chrono::steady_clock::time_point retiredAt;
};

int main(int argc, char **argv) {
  if (argc > 1 && strcmp(argv[1], "reset") == 0) {
    return resetStaleAccessory();
  }

  signal(SIGINT, onSignal);
  signal(SIGTERM, onSignal);
  signal(SIGUSR2, onResumeSignal);

  /*
   * AA_LOG_DEBUG=1 turns on aasdk's own debug logging.  The messenger
   * then prints one line per received message with its channel id, which
   * is how we tell "the phone stopped sending video" apart from "we
   * stopped reading it".
   */
  if (getenv("AA_LOG_DEBUG") != nullptr) {
    aasdk::common::ModernLogger::getInstance().setLevel(
        aasdk::common::LogLevel::DEBUG);
  }

  libusb_context *context = nullptr;
  int result = libusb_init(&context);
  if (result != 0) {
    logf("libusb_init failed: %d", result);
    return 1;
  }
  logf("libusb initialised");

  libusb_hotplug_callback_handle leftCallback = 0;
  int hotplugResult = libusb_hotplug_register_callback(
      context, LIBUSB_HOTPLUG_EVENT_DEVICE_LEFT, LIBUSB_HOTPLUG_NO_FLAGS,
      0x18D1, LIBUSB_HOTPLUG_MATCH_ANY, LIBUSB_HOTPLUG_MATCH_ANY,
      &onHotplugLeft, nullptr, &leftCallback);
  if (hotplugResult != LIBUSB_SUCCESS) {
    logf("usb: device-left hotplug registration failed: %d", hotplugResult);
    leftCallback = 0;
  }

  aasdk::usb::USBWrapper usbWrapper(context);
  boost::asio::io_service ioService;

  aasdk::usb::AccessoryModeQueryFactory queryFactory(usbWrapper, ioService);
  aasdk::usb::AccessoryModeQueryChainFactory queryChainFactory(
      usbWrapper, ioService, queryFactory);

  auto hub = std::make_shared<aasdk::usb::USBHub>(usbWrapper, ioService,
                                                  queryChainFactory);

  /* One persistent ACUA touch thread; attach/detach brackets each session. */
  auto touchService = std::make_shared<AcuaTouchSource>();
  if (!touchService->start()) {
    logf("touch: failed to start ACUA service");
  }
  /* Persistent physical-key listener (HOME toggles native vs projection). */
  HomeKeyController keyController;
  AcuaKeySource keyService([&keyController]() {
    keyController.onHomePress();
  });
  if (!keyService.start()) {
    logf("keys: failed to start ACUA key service");
  }
  auto voiceIn = std::make_shared<SoundVoiceIn>();

  /* URB completions are delivered from libusb_handle_events(). */
  std::thread usbThread([context]() {
    while (g_usbRunning.load()) {
      int rc = libusb_handle_events(context);
      if (rc != 0 && g_usbRunning.load()) {
        logf("libusb_handle_events: %d", rc);
      }
    }
  });

  /* Keeps ioService::run() alive across phone disconnect/reconnect cycles. */
  auto work = std::make_shared<boost::asio::io_service::work>(ioService);
  std::thread asioThread([&ioService]() {
    try {
      ioService.run();
    } catch (const std::exception &e) {
      logf("io_service terminated: %s", e.what());
    }
  });

  auto armHub = [&](const std::shared_ptr<HubDelivery> &delivery) {
    auto hubPromise = aasdk::usb::IUSBHub::Promise::defer(ioService);
    hubPromise->then(
        [delivery](aasdk::usb::DeviceHandle handle) {
          std::lock_guard<std::mutex> lock(delivery->mutex);
          if (!delivery->aborted) {
            delivery->handle = std::move(handle);
            delivery->haveHandle = true;
          }
          delivery->cv.notify_all();
        },
        [delivery](const aasdk::error::Error &e) {
          std::lock_guard<std::mutex> lock(delivery->mutex);
          delivery->aborted = true;
          delivery->error = e.what();
          delivery->cv.notify_all();
        });
    hub->start(std::move(hubPromise));
  };

  std::vector<RetiredSession> retired;
  auto pruneRetired = [&](bool force) {
    const auto now = std::chrono::steady_clock::now();
    for (auto it = retired.begin(); it != retired.end();) {
      const bool aged =
          now - it->retiredAt >= std::chrono::milliseconds(750);
      if (it->session.use_count() == 1 && (force || aged)) {
        it = retired.erase(it);
      } else {
        ++it;
      }
    }
  };

  auto clearActiveConnection =
      [](const std::shared_ptr<ConnectionState> &connection) {
        std::lock_guard<std::mutex> lock(g_hotplug.mutex);
        if (g_hotplug.activeConnection == connection) {
          g_hotplug.activeDevice = nullptr;
          g_hotplug.activeConnection.reset();
        }
      };

  std::shared_ptr<Session> session;
  std::shared_ptr<ConnectionState> connection;
  uint64_t seenProjectionRevision = 0;
  auto delivery = std::make_shared<HubDelivery>();

  armHub(delivery);
  logf("waiting for an Android Auto phone on the USB port");

  while (g_running.load()) {
    pruneRetired(false);

    if (g_resumeRequested) {
      g_resumeRequested = 0;
      if (session) {
        logf("resume: projected focus requested (SIGUSR2)");
        session->requestProjectedFocus();
      } else {
        logf("resume: SIGUSR2 with no active Android Auto session");
      }
    }

    if (session) {
      bool disconnected = false;
      bool projectionChanged = false;
      bool projected = false;
      std::string reason;
      std::string projectionReason;
      {
        std::unique_lock<std::mutex> lock(connection->mutex);
        connection->cv.wait_for(
            lock, std::chrono::milliseconds(200), [&]() {
              return connection->disconnected || !g_running.load() ||
                     connection->projectionRevision != seenProjectionRevision;
            });
        if (connection->disconnected) {
          disconnected = true;
          reason = connection->reason;
        }
        if (connection->projectionRevision != seenProjectionRevision) {
          seenProjectionRevision = connection->projectionRevision;
          projectionChanged = true;
          projected = connection->projectionActive;
          projectionReason = connection->projectionReason;
        }
      }
      if (!g_running.load()) {
        break;
      }
      if (disconnected) {
        logf("session: phone disconnected (%s)",
             reason.empty() ? "unknown" : reason.c_str());
        clearActiveConnection(connection);
        keyController.setSession(nullptr);
        keyController.setProjecting(false);
        session->beginShutdown();
        logf("session: native UI and touch restored");
        session->shutdownIo();
        logf("session: I/O stopped; waiting for next phone");

        retired.push_back({session, std::chrono::steady_clock::now()});
        session.reset();
        connection.reset();
        seenProjectionRevision = 0;

        /*
         * Let the io-usb DEVICE_LEFT event mark the removed device before
         * re-arming: an unplug often surfaces first as a bulk transfer error,
         * and immediate LIBUSB_HOTPLUG_ENUMERATE would otherwise re-open the
         * dying device for a doomed handshake.
         */
        std::this_thread::sleep_for(std::chrono::milliseconds(250));

        /* Re-register the hub watcher (LIBUSB_HOTPLUG_ENUMERATE catches a
         * phone that was already plugged back in while we were tearing
         * down). */
        hub->cancel();
        delivery = std::make_shared<HubDelivery>();
        armHub(delivery);
        logf("waiting for an Android Auto phone on the USB port");
        continue;
      }
      if (projectionChanged) {
        if (projected) {
          logf("session: projection active (%s)", projectionReason.c_str());
          session->resumeProjectionUi();
        } else {
          logf("session: projection suspended (%s)",
               projectionReason.c_str());
          session->suspendProjectionUi();
        }
        keyController.setProjecting(projected);
      }
      continue;
    }

    aasdk::usb::DeviceHandle handle;
    bool gotHandle = false;
    bool aborted = false;
    std::string hubError;
    {
      std::unique_lock<std::mutex> lock(delivery->mutex);
      delivery->cv.wait_for(lock, std::chrono::milliseconds(200),
                            [&]() {
                              return delivery->haveHandle ||
                                     delivery->aborted || !g_running.load();
                            });
      if (delivery->haveHandle) {
        handle = std::move(delivery->handle);
        delivery->haveHandle = false;
        gotHandle = true;
      } else if (delivery->aborted) {
        aborted = true;
        hubError = delivery->error;
        delivery->aborted = false;
      }
    }
    if (!g_running.load()) {
      break;
    }
    if (aborted) {
      logf("hub: no device: %s", hubError.c_str());
      hub->cancel();
      delivery = std::make_shared<HubDelivery>();
      armHub(delivery);
      continue;
    }
    if (!gotHandle) {
      continue;
    }

    auto newConnection = std::make_shared<ConnectionState>();
    libusb_device *device = usbWrapper.getDevice(handle);
    bool vanished = false;
    {
      std::lock_guard<std::mutex> lock(g_hotplug.mutex);
      if (device == nullptr || libusb_device_is_removed(device)) {
        vanished = true;
      } else {
        g_hotplug.activeDevice = device;
        g_hotplug.activeConnection = newConnection;
      }
    }
    if (vanished) {
      logf("usb: device vanished before session start");
      hub->cancel();
      delivery = std::make_shared<HubDelivery>();
      armHub(delivery);
      continue;
    }

    logf("hub: AOAP device ready");
    auto newSession = std::make_shared<Session>(
        usbWrapper, ioService, touchService, voiceIn, newConnection);
    if (!newSession->start(std::move(handle))) {
      logf("session: setup failed; retrying USB discovery");
      clearActiveConnection(newConnection);
      newSession->beginShutdown();
      newSession->shutdownIo();
      retired.push_back(
          {newSession, std::chrono::steady_clock::now()});
      newSession.reset();
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
      hub->cancel();
      delivery = std::make_shared<HubDelivery>();
      armHub(delivery);
      continue;
    }

    session = std::move(newSession);
    connection = std::move(newConnection);
    seenProjectionRevision = 0;
    keyController.setSession(session);
    keyController.setProjecting(false);
  }

  logf("shutting down");
  keyController.setSession(nullptr);
  keyController.setProjecting(false);
  if (session) {
    clearActiveConnection(connection);
    session->beginShutdown();
    logf("shutdown: input stopped");
    session->shutdownIo();
    logf("shutdown: session I/O stopped");
    retired.push_back({session, std::chrono::steady_clock::now()});
    session.reset();
    connection.reset();
  }

  hub->cancel();
  {
    std::mutex m;
    std::condition_variable cv;
    bool done = false;
    ioService.post([&m, &cv, &done]() {
      {
        std::lock_guard<std::mutex> lock(m);
        done = true;
      }
      cv.notify_all();
    });
    std::unique_lock<std::mutex> lock(m);
    cv.wait_for(lock, std::chrono::seconds(2), [&done]() { return done; });
  }
  logf("shutdown: hub cancelled");

  /* Let cancelled bulk transfers complete and release their handles while
   * both the asio and libusb event threads are still running. */
  for (int i = 0; i < 100; ++i) {
    pruneRetired(true);
    if (retired.empty()) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(500));

  voiceIn->shutdown();
  logf("shutdown: Sound VoiceIn stopped");
  keyService.stop();
  touchService->stop();

  work.reset();
  logf("shutdown: work reset");
  ioService.stop();
  logf("shutdown: io_service stopped");

  asioThread.join();
  logf("shutdown: asio thread joined");

  /* Execute any handlers still queued in the stopped io_service so their
   * captured USB handles are released before libusb_exit(). */
  ioService.reset();
  while (ioService.poll() > 0) {
  }

  g_usbRunning.store(false);
  usbThread.join();
  logf("shutdown: usb thread joined");

  retired.clear();
  hub.reset();
  logf("shutdown: hub reset");
  if (leftCallback != 0) {
    libusb_hotplug_deregister_callback(context, leftCallback);
  }
  libusb_exit(context);
  logf("shutdown: libusb exited");

  logf("done");
  return 0;
}