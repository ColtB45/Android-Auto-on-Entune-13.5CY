/*
 * screen_video.h - H.264 decode + QNX Screen presentation for aa-app.
 *
 * The 13.5CY has no hardware video decoder and the display pipeline only
 * accepts packed RGB formats (graphics.conf: rgba8888 rgbx8888 rgba5551
 * rgb565 rgb888), so frames are decoded by AOSP libavc into planar
 * YUV420P and converted to RGBA8888 in software before the blit.
 *
 * libavc is the decoder Android itself uses.  Its ARMv7 NEON kernels are
 * patched for this kernel (patches/libavc-qnx-armv7-unaligned-neon.patch):
 * single-lane .16/.32 NEON loads and vld4.16 transposes fault on unaligned
 * addresses here, so they are replaced with .8 loads or scalar ldr/str.
 *
 * The window is a top-level 800x480 application window with a very high
 * Z-order: Entune's HMI layer sits between 100000 and 1000000, so
 * anything lower is composited underneath it.
 */
#ifndef AA_SCREEN_VIDEO_H
#define AA_SCREEN_VIDEO_H

#include <cstddef>
#include <cstdint>
#include <vector>

namespace aa {

class ScreenVideo {
 public:
  ScreenVideo();
  ~ScreenVideo();

  /* Creates the window and the decoder.  Safe to call twice. */
  bool init(int width = 800, int height = 480);

  /* Feeds Annex-B H.264 bytes (codec config or media frames). */
  void feed(const uint8_t *data, size_t size);

  /* Hide/show the existing window without losing decoder state. */
  bool setVisible(bool visible);

  /* Destroys the window and the decoder. */
  void shutdown();

  bool ready() const { return window_ != nullptr && decoder_ != nullptr; }
  int frames() const { return frames_; }

 private:
  bool createWindow();
  bool startDecoder();
  bool decodeHeader();
  void decodePending();
  void present(const uint8_t *y, const uint8_t *u, const uint8_t *v,
               int yStride, int uStride, int w, int h);

  void *context_;
  void *window_;
  void *buffers_[2];
  uint8_t *pointers_[2];
  int strides_[2];
  int bufferCount_;
  int bufferIndex_;

  void *decoder_; /* iv_obj_t* */
  uint8_t *planes_[3];
  uint32_t planeSize_[3];
  int planeCount_;
  int picWidth_;
  int picHeight_;
  bool headerDone_;
  bool profile_;
  uint64_t decodeNs_;
  uint64_t presentNs_;
  uint64_t convertNs_;
  uint64_t postNs_;
  int profileFrames_;

  /* Bytes handed to libavc but not consumed yet.  libavc decodes whole
   * access units, so a partial frame has to be carried to the next feed. */
  std::vector<uint8_t> pending_;

  int width_;
  int height_;
  int frames_;
  bool failed_;

  /* Nearest-neighbour lookup tables for the scaled fallback path. */
  std::vector<int> xmap_;
  std::vector<int> ymap_;
  int mapSrcW_ = -1;
  int mapSrcH_ = -1;
};

}  // namespace aa

#endif /* AA_SCREEN_VIDEO_H */