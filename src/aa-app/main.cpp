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

#include <atomic>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

#include <fcntl.h>
#include <pthread.h>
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

namespace {

std::atomic<bool> g_running(true);

void onSignal(int) {
  g_running.store(false);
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

/* Target panel: 800x480 WVGA, capacitive touch. */
constexpr int kDisplayWidth = 800;
constexpr int kDisplayHeight = 480;
constexpr int kDensity = 160;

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
            aasdk::messenger::IMessenger::Pointer messenger)
      : strand_(strand),
        frames_(0),
        sessionId_(0),
        file_(nullptr),
        capture_(getenv("AA_CAPTURE") != nullptr),
        videoStarted_(false) {
    service_ = std::make_shared<
        aasdk::channel::mediasink::video::VideoMediaSinkService>(
        strand_, messenger, aasdk::messenger::ChannelId::MEDIA_SINK_VIDEO);
  }

  void start() {
    service_->receive(shared_from_this());
  }

  /*
   * The decoder and the Screen window are created on the first frame so
   * that a failed display init never blocks the protocol handshake, and
   * so the window only exists while a projection is actually running.
   */
  void ensureVideo() {
    if (videoStarted_) {
      return;
    }
    videoStarted_ = true;
    if (!video_.init(kDisplayWidth, kDisplayHeight)) {
      logf("video: display init failed; frames will be dropped");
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
     * late ack stalls the phone's encoder permanently.
     */
    response.set_max_unacked(30);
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

  void onMediaChannelStartIndication(
      const aap_protobuf::service::media::shared::message::Start &indication)
      override {
    sessionId_ = indication.session_id();
    logf("video: start session %d configuration %u", (int)sessionId_,
         (unsigned)indication.configuration_index());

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
    closeFile();
    service_->receive(shared_from_this());
  }

  void onMediaWithTimestampIndication(
      aasdk::messenger::Timestamp::ValueType timestamp,
      const aasdk::common::DataConstBuffer &buffer) override {
    ++frames_;

    if (frames_ <= 60 || frames_ % 100 == 0) {
      logf("video: frame %d ts %llu size %zu", frames_,
           (unsigned long long)timestamp, buffer.size);
    }

    writeFrame(buffer);

    ensureVideo();
    if (buffer.size > 0) {
      video_.feed(buffer.cdata, buffer.size);
    }

    sendAck();
    service_->receive(shared_from_this());
  }

  /* MEDIA_MESSAGE_CODEC_CONFIG: SPS/PPS ahead of the first frame. */
  void onMediaIndication(const aasdk::common::DataConstBuffer &buffer)
      override {
    logf("video: codec config %zu bytes", buffer.size);
    writeFrame(buffer);

    ensureVideo();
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
    logf("video: focus request mode %d reason %d", (int)request.mode(),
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

    service_->receive(shared_from_this());
  }

  void onChannelError(const aasdk::error::Error &e) override {
    logf("video: channel error: %s", e.what());
    closeFile();
  }

 private:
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

    logf("input: touch (%d,%d) action %d", x, y, action);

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
 * Microphone source channel (ChannelId::MEDIA_SOURCE_MICROPHONE).
 *
 * The phone will not start projection unless the head unit advertises a
 * microphone, so this channel is mandatory.  We accept the open and the
 * setup request but never send audio: voice input is not wired up yet.
 */
class MicrophoneSource
    : public aasdk::channel::mediasource::IMediaSourceServiceEventHandler,
      public std::enable_shared_from_this<MicrophoneSource> {
 public:
  MicrophoneSource(boost::asio::io_service::strand &strand,
                   aasdk::messenger::IMessenger::Pointer messenger)
      : strand_(strand) {
    service_ =
        std::make_shared<aasdk::channel::mediasource::MediaSourceService>(
            strand_, messenger,
            aasdk::messenger::ChannelId::MEDIA_SOURCE_MICROPHONE);
  }

  void start() { service_->receive(shared_from_this()); }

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
    logf("microphone: request open=%d", (int)request.open());

    aap_protobuf::service::media::source::message::MicrophoneResponse
        response;
    response.set_status(0);
    response.set_session_id(0);

    auto promise = aasdk::channel::SendPromise::defer(strand_);
    promise->then([]() { logf("microphone: response sent"); },
                  [](const aasdk::error::Error &e) {
                    logf("microphone: response failed: %s", e.what());
                  });
    service_->sendMicrophoneOpenResponse(response, std::move(promise));

    service_->receive(shared_from_this());
  }

  void onMediaChannelAckIndication(
      const aap_protobuf::service::media::source::message::Ack &) override {
    service_->receive(shared_from_this());
  }

  void onChannelError(const aasdk::error::Error &e) override {
    logf("microphone: channel error: %s", e.what());
  }

 private:
  boost::asio::io_service::strand &strand_;
  aasdk::channel::mediasource::IMediaSourceService::Pointer service_;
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

/*
 * Media audio sink channel (ChannelId::MEDIA_SINK_MEDIA_AUDIO).
 *
 * Advertised because the phone requires somewhere to send media audio.
 * The samples are counted and discarded for now; playback is a later
 * milestone.  Every frame is acked so the phone's flow control keeps
 * running.
 */
class AudioSink
    : public aasdk::channel::mediasink::audio::IAudioMediaSinkServiceEventHandler,
      public std::enable_shared_from_this<AudioSink> {
 public:
  AudioSink(boost::asio::io_service::strand &strand,
            aasdk::messenger::IMessenger::Pointer messenger,
            aasdk::messenger::ChannelId channelId, const char *tag)
      : strand_(strand), tag_(tag), frames_(0), bytes_(0), sessionId_(0) {
    service_ = std::make_shared<
        aasdk::channel::mediasink::audio::AudioMediaSinkService>(
        strand_, messenger, channelId);
  }

  void start() { service_->receive(shared_from_this()); }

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
    response.add_configuration_indices(0);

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
    alog("start session %d configuration %u", (int)sessionId_,
         (unsigned)indication.configuration_index());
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

    if (frames_ <= 5 || frames_ % 500 == 0) {
      alog("frame %d size %zu total %llu", frames_, buffer.size,
           (unsigned long long)bytes_);
    }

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
  Session(aasdk::usb::IUSBWrapper &usbWrapper, boost::asio::io_service &ioService)
      : usbWrapper_(usbWrapper),
        ioService_(ioService),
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

  /* Build the stack on top of an already-resolved AOAP device handle. */
  void start(aasdk::usb::DeviceHandle handle) {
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
      videoSink_ = std::make_shared<VideoSink>(videoStrand_, messenger_);
      audioSink_ = std::make_shared<AudioSink>(
          audioStrand_, messenger_,
          aasdk::messenger::ChannelId::MEDIA_SINK_MEDIA_AUDIO, "audio");
      guidanceSink_ = std::make_shared<AudioSink>(
          guidanceStrand_, messenger_,
          aasdk::messenger::ChannelId::MEDIA_SINK_GUIDANCE_AUDIO, "guidance");
      inputSource_ = std::make_shared<InputSource>(inputStrand_, messenger_);
      touchCommands_ = std::make_shared<TouchCommandFile>(inputStrand_, ioService_,
                                               inputSource_);
      microphoneSource_ =
          std::make_shared<MicrophoneSource>(microphoneStrand_, messenger_);
      mediaPlayback_ =
          std::make_shared<MediaPlayback>(playbackStrand_, messenger_);
    } catch (const std::exception &e) {
      logf("session setup failed: %s", e.what());
      return;
    }

    controlChannel_->receive(shared_from_this());
    sendVersionRequest();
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

    /* Offline cross-check against the Desktop Head Unit reference. */
    {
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
        logf("sdp hex: %s", hex.c_str());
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
    controlChannel_->receive(shared_from_this());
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
    logf("ping response %lld", (long long)response.timestamp());
    controlChannel_->receive(shared_from_this());
  }

  void onChannelError(const aasdk::error::Error &e) override {
    logf("control channel error: %s", e.what());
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

  aasdk::usb::IUSBWrapper &usbWrapper_;
  boost::asio::io_service &ioService_;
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

int main(int argc, char **argv) {
  if (argc > 1 && strcmp(argv[1], "reset") == 0) {
    return resetStaleAccessory();
  }

  signal(SIGINT, onSignal);
  signal(SIGTERM, onSignal);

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

  aasdk::usb::USBWrapper usbWrapper(context);
  boost::asio::io_service ioService;

  aasdk::usb::AccessoryModeQueryFactory queryFactory(usbWrapper, ioService);
  aasdk::usb::AccessoryModeQueryChainFactory queryChainFactory(
      usbWrapper, ioService, queryFactory);

  auto hub = std::make_shared<aasdk::usb::USBHub>(usbWrapper, ioService,
                                                  queryChainFactory);

  /* URB completions are delivered from libusb_handle_events(). */
  std::thread usbThread([context]() {
    while (g_running.load()) {
      int rc = libusb_handle_events(context);
      if (rc != 0) {
        logf("libusb_handle_events: %d", rc);
      }
    }
  });

  /* Keeps ioService::run() alive for the whole session. */
  auto work = std::make_shared<boost::asio::io_service::work>(ioService);
  std::thread asioThread([&ioService]() {
    try {
      ioService.run();
    } catch (const std::exception &e) {
      logf("io_service terminated: %s", e.what());
    }
  });

  std::shared_ptr<Session> session;
  auto hubPromise = aasdk::usb::IUSBHub::Promise::defer(ioService);
  hubPromise->then(
      [&](aasdk::usb::DeviceHandle handle) {
        logf("hub: AOAP device ready");
        session = std::make_shared<Session>(usbWrapper, ioService);
        session->start(std::move(handle));
      },
      [](const aasdk::error::Error &e) {
        logf("hub: no device: %s", e.what());
      });

  logf("waiting for an Android Auto phone on the USB port");
  hub->start(std::move(hubPromise));

  while (g_running.load()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }

  logf("shutting down");
  hub->cancel();
  logf("shutdown: hub cancelled");
  work.reset();
  logf("shutdown: work reset");
  ioService.stop();
  logf("shutdown: io_service stopped");

  asioThread.join();
  logf("shutdown: asio thread joined");
  usbThread.join();
  logf("shutdown: usb thread joined");

  session.reset();
  logf("shutdown: session reset");
  hub.reset();
  logf("shutdown: hub reset");
  libusb_exit(context);
  logf("shutdown: libusb exited");

  logf("done");
  return 0;
}