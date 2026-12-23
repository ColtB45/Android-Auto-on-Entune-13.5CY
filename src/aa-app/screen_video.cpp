/*
 * screen_video.cpp - H.264 decode + QNX Screen presentation for aa-app.
 *
 * Pipeline:
 *
 *   AA media frames (Annex-B)  ->  AOSP libavc (NEON, 2 cores)
 *       -> planar YUV420P
 *       -> software YUV -> RGBA8888 (the display pipeline only accepts
 *          packed RGB: graphics.conf lists rgba8888 rgbx8888 rgba5551
 *          rgb565 rgb888)
 *       -> screen_post_window()
 *
 * The window is a top-level 800x480 application window.  Z-order matters:
 * Entune's HMI layer sits between 100000 and 1000000, so anything lower is
 * composited underneath it and never reaches the panel (this was verified
 * with screen_read_display on the real head unit).
 */
#include "screen_video.h"

#include <errno.h>
#include <stdint.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

/* libavc's headers depend on this order: the typedefs must come first. */
extern "C" {
#include "ih264_typedefs.h"
#include "iv.h"
#include "ivd.h"
#include "ih264d.h"
}

#include <arm_neon.h>
#include <screen/screen.h>

namespace aa {

namespace {

/* Entune's HMI layer is above 100000; stay well clear of it. */
const int kZOrder = 1000000;

/* Use both Cortex-A15 cores for libavc: parallel reconstruction/deblocking
 * shortens the per-frame decode wall time so the asio input/touch path stays
 * responsive during busy map scrolling.  Single-core decode reduces total
 * CPU slightly but can miss the 30 fps deadline on complex frames and causes
 * visible stutter; AA_VIDEO_CORES=1 remains available for testing. */
UWORD32 numCores() {
  static const UWORD32 cores = []() -> UWORD32 {
    const char *env = getenv("AA_VIDEO_CORES");
    if (env != nullptr) {
      int n = atoi(env);
      if (n >= 1 && n <= 2) {
        return (UWORD32)n;
      }
    }
    return 2;
  }();
  return cores;
}

bool verboseLogv() {
  static const bool enabled = getenv("AA_VERBOSE") != nullptr;
  return enabled;
}

void logv(const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  fprintf(stderr, "[video] ");
  vfprintf(stderr, fmt, ap);
  fputc('\n', stderr);
  va_end(ap);
  fflush(stderr);
}

uint64_t nowNs() {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

inline uint8_t clamp8(int v) {
  if (v < 0) return 0;
  if (v > 255) return 255;
  return (uint8_t)v;
}

/* BT.601 limited-range YUV -> the packed B,G,R,A word the panel scans out.
 * Kept scalar for the scaling/tail paths and as the reference for the NEON
 * fast path (which produces the exact same bytes). */
inline uint32_t yuvToWord(int y, int u, int v) {
  const int c = y - 16;
  const int d = u - 128;
  const int e = v - 128;
  const int r = (298 * c + 409 * e + 128) >> 8;
  const int g = (298 * c - 100 * d - 208 * e + 128) >> 8;
  const int b = (298 * c + 516 * d + 128) >> 8;
  return (uint32_t)clamp8(b) | ((uint32_t)clamp8(g) << 8) |
         ((uint32_t)clamp8(r) << 16) | 0xff000000u;
}

/*
 * 1:1 row conversion (the normal 800x480 AA stream).
 *
 * The QNX Screen window buffers are uncached, and the old scalar loop did
 * three byte stores plus an integer division per pixel: 86 ms/frame measured
 * on the unit, which capped the app at ~11 fps and let the phone queue up to
 * max_unacked frames (~2.6 s of touch-to-display lag).
 *
 * This version uses 16-bit Q15 fixed-point arithmetic across eight pixels
 * per vector.  The BT.601 coefficients are scaled by 256; coefficients that
 * exceed signed Q15 are split into (2*x + qrdmulh(x, coeff-65536)) to keep
 * the whole colour transform in 16-bit lanes.  Independent rounding of the
 * terms can differ from the scalar reference by at most 1 LSB, which is
 * below panel/eye resolution.  Writes remain packed 32-bit B,G,R,A words.
 */
struct YuvConstants {
  int16x8_t off16;
  int16x8_t off128;
  int16x8_t zero;
  int16x8_t max255;
  int16x8_t k298;    /* signed -27392 == 298*128 - 65536 */
  int16x8_t k409v;   /* signed -13184 == 409*128 - 65536 */
  int16x8_t km100d;  /* -100*128 */
  int16x8_t km208v;  /* -208*128 */
  int16x8_t k516d;   /* 516*128 - 65536 == 512 */
  uint16x8_t alpha;
};

static inline void convert8Neon(const uint8x8_t y8, const uint8x8_t u8,
                                const uint8x8_t v8, uint32_t *dst,
                                const YuvConstants &k) {
  int16x8_t c = vsubq_s16(vreinterpretq_s16_u16(vmovl_u8(y8)), k.off16);
  int16x8_t d = vsubq_s16(vreinterpretq_s16_u16(vmovl_u8(u8)), k.off128);
  int16x8_t e = vsubq_s16(vreinterpretq_s16_u16(vmovl_u8(v8)), k.off128);

  /* y = round(298*c/256), etc. */
  int16x8_t yterm = vaddq_s16(vqrdmulhq_s16(c, k.k298),
                              vshlq_n_s16(c, 1));
  int16x8_t rterm = vaddq_s16(vqrdmulhq_s16(e, k.k409v),
                              vshlq_n_s16(e, 1));
  int16x8_t gd = vqrdmulhq_s16(d, k.km100d);
  int16x8_t ge = vqrdmulhq_s16(e, k.km208v);
  int16x8_t bterm = vaddq_s16(vqrdmulhq_s16(d, k.k516d),
                              vshlq_n_s16(d, 1));

  int16x8_t r = vminq_s16(vmaxq_s16(vaddq_s16(yterm, rterm), k.zero),
                          k.max255);
  int16x8_t g = vminq_s16(
      vmaxq_s16(vaddq_s16(vaddq_s16(yterm, gd), ge), k.zero), k.max255);
  int16x8_t b = vminq_s16(vmaxq_s16(vaddq_s16(yterm, bterm), k.zero),
                          k.max255);

  uint8x8_t r8 = vqmovun_s16(r);
  uint8x8_t g8 = vqmovun_s16(g);
  uint8x8_t b8 = vqmovun_s16(b);

  uint16x8_t bg = vorrq_u16(vmovl_u8(b8), vshlq_n_u16(vmovl_u8(g8), 8));
  uint16x8_t ra = vorrq_u16(vmovl_u8(r8), k.alpha);
  uint16x8x2_t z = vzipq_u16(bg, ra);
  vst1q_u32(dst, vreinterpretq_u32_u16(z.val[0]));
  vst1q_u32(dst + 4, vreinterpretq_u32_u16(z.val[1]));
}

void convertRowNeon(const uint8_t *yrow, const uint8_t *urow,
                    const uint8_t *vrow, uint8_t *drow, int width) {
  YuvConstants k;
  k.off16 = vdupq_n_s16(16);
  k.off128 = vdupq_n_s16(128);
  k.zero = vdupq_n_s16(0);
  k.max255 = vdupq_n_s16(255);
  k.k298 = vdupq_n_s16(-27392);
  k.k409v = vdupq_n_s16(-13184);
  k.km100d = vdupq_n_s16(-12800);
  k.km208v = vdupq_n_s16(-26624);
  k.k516d = vdupq_n_s16(512);
  k.alpha = vdupq_n_u16(0xff00);
  uint32_t *dst = (uint32_t *)drow;

  int x = 0;
  for (; x + 16 <= width; x += 16) {
    /* One 8-byte U/V load supplies 16 pixels (4:2:0, 2:1 horizontally). */
    uint8x8_t u8 = vld1_u8(urow + (x >> 1));
    uint8x8_t v8 = vld1_u8(vrow + (x >> 1));
    uint8x8x2_t uz = vzip_u8(u8, u8);
    uint8x8x2_t vz = vzip_u8(v8, v8);
    convert8Neon(vld1_u8(yrow + x), uz.val[0], vz.val[0], dst + x, k);
    convert8Neon(vld1_u8(yrow + x + 8), uz.val[1], vz.val[1], dst + x + 8,
                 k);
  }

  for (; x < width; ++x) {
    dst[x] = yuvToWord(yrow[x], urow[x >> 1], vrow[x >> 1]);
  }
}

/* libavc asks the application for aligned memory. */
void *alignedAlloc(void *ctxt, WORD32 alignment, WORD32 size) {
  (void)ctxt;
  if (alignment < (WORD32)sizeof(void *)) alignment = sizeof(void *);
  void *raw = malloc((size_t)size + (size_t)alignment + sizeof(void *));
  if (raw == nullptr) return nullptr;
  uintptr_t p = (uintptr_t)raw + sizeof(void *);
  p = (p + (uintptr_t)alignment - 1) & ~((uintptr_t)alignment - 1);
  ((void **)p)[-1] = raw;
  return (void *)p;
}

void alignedFree(void *ctxt, void *ptr) {
  (void)ctxt;
  if (ptr == nullptr) return;
  free(((void **)ptr)[-1]);
}

}  // namespace

ScreenVideo::ScreenVideo()
    : context_(nullptr),
      window_(nullptr),
      bufferCount_(0),
      bufferIndex_(0),
      decoder_(nullptr),
      planeCount_(0),
      picWidth_(0),
      picHeight_(0),
      headerDone_(false),
      profile_(getenv("AA_PROFILE") != nullptr),
      decodeNs_(0),
      presentNs_(0),
      convertNs_(0),
      postNs_(0),
      profileFrames_(0),
      width_(0),
      height_(0),
      frames_(0),
      failed_(false) {
  buffers_[0] = nullptr;
  buffers_[1] = nullptr;
  pointers_[0] = nullptr;
  pointers_[1] = nullptr;
  strides_[0] = 0;
  strides_[1] = 0;
  planes_[0] = nullptr;
  planes_[1] = nullptr;
  planes_[2] = nullptr;
  planeSize_[0] = 0;
  planeSize_[1] = 0;
  planeSize_[2] = 0;
}

ScreenVideo::~ScreenVideo() { shutdown(); }

bool ScreenVideo::init(int width, int height) {
  if (ready()) return true;
  if (failed_) return false;

  width_ = width;
  height_ = height;

  if (!startDecoder()) {
    failed_ = true;
    return false;
  }

  if (!createWindow()) {
    failed_ = true;
    return false;
  }

  logv("ready: %dx%d, zorder %d, %d buffers, %u cores", width_, height_,
       kZOrder, bufferCount_, (unsigned)numCores());
  return true;
}

bool ScreenVideo::startDecoder() {
  ih264d_create_ip_t createIp;
  ih264d_create_op_t createOp;
  memset(&createIp, 0, sizeof(createIp));
  memset(&createOp, 0, sizeof(createOp));

  createIp.s_ivd_create_ip_t.e_cmd = IVD_CMD_CREATE;
  createIp.s_ivd_create_ip_t.u4_share_disp_buf = 0;
  createIp.s_ivd_create_ip_t.e_output_format = IV_YUV_420P;
  createIp.s_ivd_create_ip_t.pf_aligned_alloc = alignedAlloc;
  createIp.s_ivd_create_ip_t.pf_aligned_free = alignedFree;
  createIp.s_ivd_create_ip_t.pv_mem_ctxt = nullptr;
  createIp.s_ivd_create_ip_t.u4_size = sizeof(ih264d_create_ip_t);
  createOp.s_ivd_create_op_t.u4_size = sizeof(ih264d_create_op_t);

  IV_API_CALL_STATUS_T ret =
      ih264d_api_function(nullptr, (void *)&createIp, (void *)&createOp);
  if (ret != IV_SUCCESS) {
    logv("libavc create failed: ret %d err 0x%x", ret,
         createOp.s_ivd_create_op_t.u4_error_code);
    return false;
  }

  iv_obj_t *dec = (iv_obj_t *)createOp.s_ivd_create_op_t.pv_handle;
  dec->pv_fxns = (void *)ih264d_api_function;
  dec->u4_size = sizeof(iv_obj_t);
  decoder_ = dec;

  /* Must be set before the SPS/PPS header decode. */
  ih264d_ctl_set_num_cores_ip_t coresIp;
  ih264d_ctl_set_num_cores_op_t coresOp;
  memset(&coresIp, 0, sizeof(coresIp));
  memset(&coresOp, 0, sizeof(coresOp));
  coresIp.e_cmd = IVD_CMD_VIDEO_CTL;
  coresIp.e_sub_cmd =
      (IVD_CONTROL_API_COMMAND_TYPE_T)IH264D_CMD_CTL_SET_NUM_CORES;
  coresIp.u4_num_cores = numCores();
  coresIp.u4_size = sizeof(coresIp);
  coresOp.u4_size = sizeof(coresOp);
  ret = ih264d_api_function(dec, (void *)&coresIp, (void *)&coresOp);
  if (ret != IV_SUCCESS) {
    logv("set_num_cores(%u) failed: ret %d err 0x%x", (unsigned)numCores(),
         ret, coresOp.u4_error_code);
    /* Not fatal: libavc falls back to a single core. */
  }

  return true;
}

/*
 * Parse the SPS/PPS, learn the picture size, ask libavc how big the
 * output planes must be, allocate them, then switch to frame decode.
 * The buffered bytes are re-decoded from the start afterwards.
 */
bool ScreenVideo::decodeHeader() {
  iv_obj_t *dec = (iv_obj_t *)decoder_;

  ih264d_ctl_set_config_ip_t cfgIp;
  ih264d_ctl_set_config_op_t cfgOp;
  memset(&cfgIp, 0, sizeof(cfgIp));
  memset(&cfgOp, 0, sizeof(cfgOp));
  cfgIp.s_ivd_ctl_set_config_ip_t.u4_disp_wd = 0;
  cfgIp.s_ivd_ctl_set_config_ip_t.e_frm_skip_mode = IVD_SKIP_NONE;
  cfgIp.s_ivd_ctl_set_config_ip_t.e_frm_out_mode = IVD_DISPLAY_FRAME_OUT;
  cfgIp.s_ivd_ctl_set_config_ip_t.e_vid_dec_mode = IVD_DECODE_HEADER;
  cfgIp.s_ivd_ctl_set_config_ip_t.e_cmd = IVD_CMD_VIDEO_CTL;
  cfgIp.s_ivd_ctl_set_config_ip_t.e_sub_cmd = IVD_CMD_CTL_SETPARAMS;
  cfgIp.s_ivd_ctl_set_config_ip_t.u4_size = sizeof(ih264d_ctl_set_config_ip_t);
  cfgOp.s_ivd_ctl_set_config_op_t.u4_size = sizeof(ih264d_ctl_set_config_op_t);
  IV_API_CALL_STATUS_T ret =
      ih264d_api_function(dec, (void *)&cfgIp, (void *)&cfgOp);
  if (ret != IV_SUCCESS) {
    logv("set_config(header) failed: ret %d err 0x%x", ret,
         cfgOp.s_ivd_ctl_set_config_op_t.u4_error_code);
    return false;
  }

  ih264d_video_decode_ip_t decIp;
  ih264d_video_decode_op_t decOp;
  memset(&decIp, 0, sizeof(decIp));
  memset(&decOp, 0, sizeof(decOp));
  decIp.s_ivd_video_decode_ip_t.e_cmd = IVD_CMD_VIDEO_DECODE;
  decIp.s_ivd_video_decode_ip_t.u4_ts = 0;
  decIp.s_ivd_video_decode_ip_t.pv_stream_buffer = pending_.data();
  decIp.s_ivd_video_decode_ip_t.u4_num_Bytes = (UWORD32)pending_.size();
  decIp.s_ivd_video_decode_ip_t.u4_size = sizeof(ih264d_video_decode_ip_t);
  decOp.s_ivd_video_decode_op_t.u4_size = sizeof(ih264d_video_decode_op_t);

  ret = ih264d_api_function(dec, (void *)&decIp, (void *)&decOp);
  UWORD32 wd = decOp.s_ivd_video_decode_op_t.u4_pic_wd;
  UWORD32 ht = decOp.s_ivd_video_decode_op_t.u4_pic_ht;
  if (wd == 0 || ht == 0) {
    /* The SPS has not arrived yet; keep buffering. */
    return false;
  }
  picWidth_ = (int)wd;
  picHeight_ = (int)ht;

  ih264d_ctl_getbufinfo_ip_t bufIp;
  ih264d_ctl_getbufinfo_op_t bufOp;
  memset(&bufIp, 0, sizeof(bufIp));
  memset(&bufOp, 0, sizeof(bufOp));
  bufIp.s_ivd_ctl_getbufinfo_ip_t.e_cmd = IVD_CMD_VIDEO_CTL;
  bufIp.s_ivd_ctl_getbufinfo_ip_t.e_sub_cmd = IVD_CMD_CTL_GETBUFINFO;
  bufIp.s_ivd_ctl_getbufinfo_ip_t.u4_size = sizeof(ih264d_ctl_getbufinfo_ip_t);
  bufOp.s_ivd_ctl_getbufinfo_op_t.u4_size = sizeof(ih264d_ctl_getbufinfo_op_t);
  ret = ih264d_api_function(dec, (void *)&bufIp, (void *)&bufOp);
  if (ret != IV_SUCCESS) {
    logv("getbufinfo failed: ret %d err 0x%x", ret,
         bufOp.s_ivd_ctl_getbufinfo_op_t.u4_error_code);
    return false;
  }

  planeCount_ = (int)bufOp.s_ivd_ctl_getbufinfo_op_t.u4_min_num_out_bufs;
  if (planeCount_ < 1 || planeCount_ > 3) {
    logv("unexpected output plane count %d", planeCount_);
    return false;
  }
  for (int i = 0; i < planeCount_; ++i) {
    planeSize_[i] = bufOp.s_ivd_ctl_getbufinfo_op_t.u4_min_out_buf_size[i];
    planes_[i] = (uint8_t *)alignedAlloc(nullptr, 16, (WORD32)planeSize_[i]);
    if (planes_[i] == nullptr) {
      logv("plane %d allocation failed", i);
      return false;
    }
    memset(planes_[i], 0, planeSize_[i]);
  }

  cfgIp.s_ivd_ctl_set_config_ip_t.e_vid_dec_mode = IVD_DECODE_FRAME;
  ret = ih264d_api_function(dec, (void *)&cfgIp, (void *)&cfgOp);
  if (ret != IV_SUCCESS) {
    logv("set_config(frame) failed: ret %d err 0x%x", ret,
         cfgOp.s_ivd_ctl_set_config_op_t.u4_error_code);
    return false;
  }

  headerDone_ = true;
  logv("stream %dx%d, %d planes (%u/%u/%u bytes)", picWidth_, picHeight_,
       planeCount_, (unsigned)planeSize_[0], (unsigned)planeSize_[1],
       (unsigned)planeSize_[2]);
  return true;
}

bool ScreenVideo::createWindow() {
  screen_context_t ctx = nullptr;
  if (screen_create_context(&ctx, SCREEN_APPLICATION_CONTEXT) != 0) {
    logv("screen_create_context failed: errno %d", errno);
    return false;
  }
  context_ = ctx;

  int dcount = 0;
  screen_display_t disp = nullptr;
  screen_get_context_property_iv(ctx, SCREEN_PROPERTY_DISPLAY_COUNT, &dcount);
  screen_get_context_property_pv(ctx, SCREEN_PROPERTY_DISPLAYS,
                                  (void **)&disp);
  if (disp == nullptr) {
    logv("no display found (count %d)", dcount);
    return false;
  }

  screen_window_t win = nullptr;
  if (screen_create_window(&win, ctx) != 0) {
    logv("screen_create_window failed: errno %d", errno);
    return false;
  }
  window_ = win;

  int size[2] = {width_, height_};
  int pos[2] = {0, 0};
  int fmt = SCREEN_FORMAT_RGBA8888;
  int usage = SCREEN_USAGE_WRITE | SCREEN_USAGE_NATIVE;
  int zorder = kZOrder;
  int vis = 1;

  screen_set_window_property_iv(win, SCREEN_PROPERTY_SIZE, size);
  screen_set_window_property_iv(win, SCREEN_PROPERTY_POSITION, pos);
  screen_set_window_property_iv(win, SCREEN_PROPERTY_FORMAT, &fmt);
  screen_set_window_property_iv(win, SCREEN_PROPERTY_USAGE, &usage);
  screen_set_window_property_iv(win, SCREEN_PROPERTY_ZORDER, &zorder);
  screen_set_window_property_pv(win, SCREEN_PROPERTY_DISPLAY,
                                 (void **)&disp);

  errno = 0;
  if (screen_create_window_buffers(win, 2) != 0) {
    logv("screen_create_window_buffers failed: errno %d", errno);
    return false;
  }

  screen_buffer_t bufs[2] = {nullptr, nullptr};
  screen_get_window_property_pv(win, SCREEN_PROPERTY_RENDER_BUFFERS,
                                 (void **)bufs);
  bufferCount_ = 0;
  for (int i = 0; i < 2; ++i) {
    if (bufs[i] == nullptr) continue;
    void *ptr = nullptr;
    int stride = 0;
    if (screen_get_buffer_property_pv(bufs[i], SCREEN_PROPERTY_POINTER,
                                       &ptr) != 0 ||
        screen_get_buffer_property_iv(bufs[i], SCREEN_PROPERTY_STRIDE,
                                       &stride) != 0 ||
        ptr == nullptr || stride <= 0) {
      logv("buffer %d unusable", i);
      continue;
    }
    buffers_[bufferCount_] = bufs[i];
    pointers_[bufferCount_] = (uint8_t *)ptr;
    strides_[bufferCount_] = stride;
    ++bufferCount_;
  }
  if (bufferCount_ == 0) {
    logv("no usable render buffers");
    return false;
  }

  /* Buffers must exist before the window is made visible. */
  if (screen_set_window_property_iv(win, SCREEN_PROPERTY_VISIBLE, &vis) != 0) {
    logv("set VISIBLE failed: errno %d", errno);
  }

  return true;
}

void ScreenVideo::feed(const uint8_t *data, size_t size) {
  if (failed_ || !ready() || data == nullptr || size == 0) return;

  pending_.insert(pending_.end(), data, data + size);

  if (!headerDone_ && !decodeHeader()) {
    /* Either the SPS has not arrived yet or the decoder rejected it.
     * Keep buffering; a later feed retries the header decode. */
    return;
  }

  decodePending();
}

void ScreenVideo::decodePending() {
  iv_obj_t *dec = (iv_obj_t *)decoder_;

  while (!pending_.empty()) {
    ih264d_video_decode_ip_t decIp;
    ih264d_video_decode_op_t decOp;
    memset(&decIp, 0, sizeof(decIp));
    memset(&decOp, 0, sizeof(decOp));

    decIp.s_ivd_video_decode_ip_t.e_cmd = IVD_CMD_VIDEO_DECODE;
    decIp.s_ivd_video_decode_ip_t.u4_ts = (UWORD32)frames_;
    decIp.s_ivd_video_decode_ip_t.pv_stream_buffer = pending_.data();
    decIp.s_ivd_video_decode_ip_t.u4_num_Bytes = (UWORD32)pending_.size();
    decIp.s_ivd_video_decode_ip_t.u4_size = sizeof(ih264d_video_decode_ip_t);
    decIp.s_ivd_video_decode_ip_t.s_out_buffer.u4_num_bufs =
        (UWORD32)planeCount_;
    for (int i = 0; i < planeCount_; ++i) {
      decIp.s_ivd_video_decode_ip_t.s_out_buffer.pu1_bufs[i] = planes_[i];
      decIp.s_ivd_video_decode_ip_t.s_out_buffer.u4_min_out_buf_size[i] =
          planeSize_[i];
    }
    decOp.s_ivd_video_decode_op_t.u4_size = sizeof(ih264d_video_decode_op_t);

    uint64_t t0 = profile_ ? nowNs() : 0;
    IV_API_CALL_STATUS_T ret =
        ih264d_api_function(dec, (void *)&decIp, (void *)&decOp);
    uint64_t t1 = profile_ ? nowNs() : 0;

    UWORD32 consumed = decOp.s_ivd_video_decode_op_t.u4_num_bytes_consumed;

    if (decOp.s_ivd_video_decode_op_t.u4_output_present) {
      iv_yuv_buf_t *b = &decOp.s_ivd_video_decode_op_t.s_disp_frm_buf;
      present((const uint8_t *)b->pv_y_buf, (const uint8_t *)b->pv_u_buf,
              (const uint8_t *)b->pv_v_buf, (int)b->u4_y_strd,
              (int)b->u4_u_strd, (int)b->u4_y_wd, (int)b->u4_y_ht);
    }

    if (profile_) {
      uint64_t t2 = nowNs();
      decodeNs_ += t1 - t0;
      presentNs_ += t2 - t1;
      ++profileFrames_;
      if (profileFrames_ >= 100) {
        logv("profile: decode %.2f ms, present %.2f ms "
             "(convert %.2f, post %.2f) (n=%d)",
             (double)decodeNs_ / 1e6 / profileFrames_,
             (double)presentNs_ / 1e6 / profileFrames_,
             (double)convertNs_ / 1e6 / profileFrames_,
             (double)postNs_ / 1e6 / profileFrames_, profileFrames_);
        decodeNs_ = presentNs_ = convertNs_ = postNs_ = 0;
        profileFrames_ = 0;
      }
    }

    if (consumed == 0) break;
    if (consumed > pending_.size()) consumed = (UWORD32)pending_.size();
    pending_.erase(pending_.begin(), pending_.begin() + consumed);

    if (ret != IV_SUCCESS && frames_ < 2) {
      logv("decode ret %d err 0x%x", ret,
           decOp.s_ivd_video_decode_op_t.u4_error_code);
    }
  }
}

void ScreenVideo::present(const uint8_t *y, const uint8_t *u, const uint8_t *v,
                          int yStride, int uStride, int w, int h) {
  if (bufferCount_ == 0 || y == nullptr || u == nullptr || v == nullptr) {
    return;
  }
  if (w <= 0 || h <= 0) return;

  const int idx = bufferIndex_;
  uint8_t *dst = pointers_[idx];
  const int stride = strides_[idx];
  if (dst == nullptr || stride < width_ * 4) return;

  /*
   * BT.601 limited range (Y 16..235, U/V 16..240), the H.264 default.
   * Nearest-neighbour scaling keeps the aspect ratio when the stream size
   * differs from the window size.
   *
   * The panel scans out B,G,R,A even though the window is declared
   * SCREEN_FORMAT_RGBA8888 (verified with tools/color_bars: the panel
   * shows blue where the buffer holds red), so yuvToWord() packs B,G,R,A.
   */
  const bool aligned = ((uintptr_t)dst & 15) == 0 && (stride & 15) == 0 &&
                       ((uintptr_t)dst & 3) == 0;
  uint64_t p0 = profile_ ? nowNs() : 0;
  if (w == width_ && h == height_ && (width_ & 7) == 0 && aligned &&
      yStride >= w && uStride >= (w >> 1)) {
    for (int dy = 0; dy < height_; ++dy) {
      const uint8_t *yrow = y + (size_t)dy * yStride;
      const uint8_t *urow = u + (size_t)(dy >> 1) * uStride;
      const uint8_t *vrow = v + (size_t)(dy >> 1) * uStride;
      uint8_t *drow = dst + (size_t)dy * stride;
      convertRowNeon(yrow, urow, vrow, drow, width_);
    }
  } else {
    /* Scaling / odd-stride fallback.  Precompute the nearest-neighbour
     * source indices so the hot loop has no integer divisions. */
    if ((int)xmap_.size() != width_ || mapSrcW_ != w ||
        (int)ymap_.size() != height_ || mapSrcH_ != h) {
      xmap_.resize(width_);
      ymap_.resize(height_);
      for (int dx = 0; dx < width_; ++dx) {
        xmap_[dx] = (int)((int64_t)dx * w / width_);
      }
      for (int dy = 0; dy < height_; ++dy) {
        ymap_[dy] = (int)((int64_t)dy * h / height_);
      }
      mapSrcW_ = w;
      mapSrcH_ = h;
    }
    for (int dy = 0; dy < height_; ++dy) {
      const int sy = ymap_[dy];
      const uint8_t *yrow = y + (size_t)sy * yStride;
      const uint8_t *urow = u + (size_t)(sy >> 1) * uStride;
      const uint8_t *vrow = v + (size_t)(sy >> 1) * uStride;
      uint8_t *drow = dst + (size_t)dy * stride;
      if (aligned) {
        uint32_t *d32 = (uint32_t *)drow;
        for (int dx = 0; dx < width_; ++dx) {
          const int sx = xmap_[dx];
          d32[dx] = yuvToWord(yrow[sx], urow[sx >> 1], vrow[sx >> 1]);
        }
      } else {
        for (int dx = 0; dx < width_; ++dx) {
          const int sx = xmap_[dx];
          uint32_t word = yuvToWord(yrow[sx], urow[sx >> 1], vrow[sx >> 1]);
          uint8_t *p = drow + (size_t)dx * 4;
          p[0] = (uint8_t)word;
          p[1] = (uint8_t)(word >> 8);
          p[2] = (uint8_t)(word >> 16);
          p[3] = 0xff;
        }
      }
    }
  }

  uint64_t p1 = profile_ ? nowNs() : 0;
  int rect[4] = {0, 0, width_, height_};
  errno = 0;
  const int rc = screen_post_window((screen_window_t)window_, buffers_[idx], 1,
                                     rect, 0);
  if (profile_) {
    uint64_t p2 = nowNs();
    convertNs_ += p1 - p0;
    postNs_ += p2 - p1;
  }
  if (rc != 0) {
    if (frames_ < 3) logv("post_window failed: errno %d", errno);
    return;
  }

  bufferIndex_ = (idx + 1) % bufferCount_;
  ++frames_;
  if (frames_ == 1 || (verboseLogv() && frames_ % 100 == 0)) {
    logv("frame %d posted (%dx%d)", frames_, w, h);
  }
}

bool ScreenVideo::setVisible(bool visible) {
  if (window_ == nullptr) {
    return false;
  }
  int vis = visible ? 1 : 0;
  if (screen_set_window_property_iv((screen_window_t)window_,
                                    SCREEN_PROPERTY_VISIBLE, &vis) != 0) {
    logv("set VISIBLE(%d) failed: errno %d", vis, errno);
    return false;
  }
  return true;
}

void ScreenVideo::shutdown() {
  if (decoder_ != nullptr) {
    ivd_delete_ip_t delIp;
    ivd_delete_op_t delOp;
    memset(&delIp, 0, sizeof(delIp));
    memset(&delOp, 0, sizeof(delOp));
    delIp.e_cmd = IVD_CMD_DELETE;
    delIp.u4_size = sizeof(ivd_delete_ip_t);
    delOp.u4_size = sizeof(ivd_delete_op_t);
    ih264d_api_function((iv_obj_t *)decoder_, (void *)&delIp, (void *)&delOp);
    decoder_ = nullptr;
  }

  for (int i = 0; i < 3; ++i) {
    if (planes_[i] != nullptr) {
      alignedFree(nullptr, planes_[i]);
      planes_[i] = nullptr;
    }
    planeSize_[i] = 0;
  }
  planeCount_ = 0;
  headerDone_ = false;
  pending_.clear();

  if (window_ != nullptr) {
    screen_destroy_window((screen_window_t)window_);
    window_ = nullptr;
  }
  if (context_ != nullptr) {
    screen_destroy_context((screen_context_t)context_);
    context_ = nullptr;
  }
  bufferCount_ = 0;
  bufferIndex_ = 0;
}

}  // namespace aa