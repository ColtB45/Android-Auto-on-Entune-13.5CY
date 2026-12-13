/*
 * h264_probe - decode /map/video.h264 with the cross-built FFmpeg only
 * (no libscreen), to isolate decoder problems from display problems.
 *
 *   h264_probe [file]
 *
 * Prints the pixel format and a checksum of the first plane for every
 * decoded frame.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <signal.h>
#include <ucontext.h>
#include <unistd.h>

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/cpu.h>
#include <libavutil/frame.h>
#include <libavutil/imgutils.h>
#include <libavutil/buffer.h>
#include <libavutil/mem.h>
}

static void onFault(int sig, siginfo_t *si, void *uc) {
  ucontext_t *u = (ucontext_t *)uc;
  unsigned *g = u->uc_mcontext.cpu.gpr;
  char buf[256];
  int n = snprintf(buf, sizeof(buf),
                   "FAULT sig=%d addr=%p pc=%08x lr=%08x sp=%08x\n",
                   sig, si->si_addr, g[15], g[14], g[13]);
  write(2, buf, n);
  for (int i = 0; i < 16; i += 4) {
    n = snprintf(buf, sizeof(buf), "  r%d=%08x r%d=%08x r%d=%08x r%d=%08x\n",
                 i, g[i], i+1, g[i+1], i+2, g[i+2], i+3, g[i+3]);
    write(2, buf, n);
  }
  _exit(139);
}

static int g_printed = 0;

/* Extra rows appended to every plane so the NEON deblocking filters can
 * overread the last macroblock row without touching an unmapped page. */
#define PAD_ROWS 32

static void pad_free(void *opaque, uint8_t *data) {
  (void)opaque;
  av_free(data);
}

static int pad_get_buffer(AVCodecContext *c, AVFrame *f, int flags) {
  int fmt = f->format;
  int w = f->width, h = f->height;
  int ls[4] = {0, 0, 0, 0};
  int hs[4] = {0, 0, 0, 0};
  int planes;

  if (fmt == AV_PIX_FMT_YUV420P || fmt == AV_PIX_FMT_YUVJ420P) {
    ls[0] = (w + 31) & ~31;
    hs[0] = h + PAD_ROWS;
    ls[1] = ls[2] = ((w + 1) / 2 + 31) & ~31;
    hs[1] = hs[2] = (h + 1) / 2 + PAD_ROWS;
    planes = 3;
  } else {
    return avcodec_default_get_buffer2(c, f, flags);
  }

  for (int i = 0; i < planes; i++) {
    size_t sz = (size_t)ls[i] * (size_t)hs[i] + 64;
    uint8_t *mem = (uint8_t *)av_malloc(sz);
    if (!mem) {
      av_frame_unref(f);
      return AVERROR(ENOMEM);
    }
    memset(mem, 0, sz);
    f->buf[i] = av_buffer_create(mem, sz, pad_free, NULL, 0);
    if (!f->buf[i]) {
      av_free(mem);
      av_frame_unref(f);
      return AVERROR(ENOMEM);
    }
    f->data[i] = mem;
    f->linesize[i] = ls[i];
  }
  f->extended_data = f->data;

  if (g_printed < 3) {
    g_printed++;
    printf("get_buffer#%d: %dx%d fmt=%d frame=%p\n", g_printed, w, h, fmt, (void *)f);
    for (int i = 0; i < planes; i++)
      printf("  plane %d data=%p size=%d linesize=%d\n", i, f->data[i],
             (int)f->buf[i]->size, f->linesize[i]);
  }
  return 0;
}

int main(int argc, char **argv) {
  struct sigaction sa;
  memset(&sa, 0, sizeof(sa));
  sa.sa_sigaction = onFault;
  sa.sa_flags = SA_SIGINFO;
  sigaction(SIGSEGV, &sa, NULL);
  sigaction(SIGBUS, &sa, NULL);
  sigaction(SIGILL, &sa, NULL);

  const char *path = argc > 1 ? argv[1] : "/map/video.h264";
  setvbuf(stdout, NULL, _IONBF, 0);

  FILE *f = fopen(path, "rb");
  if (f == nullptr) {
    printf("cannot open %s\n", path);
    return 1;
  }
  fseek(f, 0, SEEK_END);
  long size = ftell(f);
  fseek(f, 0, SEEK_SET);
  unsigned char *data = (unsigned char *)malloc((size_t)size);
  if (data == nullptr || fread(data, 1, (size_t)size, f) != (size_t)size) {
    printf("read failed\n");
    return 1;
  }
  fclose(f);
  printf("input %ld bytes\n", size);

  int cpuFlags = av_get_cpu_flags();
  printf("cpu flags=0x%x\n", cpuFlags);
  if (getenv("NOASM") != nullptr) {
    av_force_cpu_flags(0);
    printf("asm disabled\n");
  }

  printf("libs: memcpy=%p memset=%p malloc=%p free=%p av_malloc=%p av_frame_unref=%p av_packet_ref=%p\n",
         (void *)memcpy, (void *)memset, (void *)malloc, (void *)free,
         (void *)av_malloc, (void *)av_frame_unref, (void *)av_packet_ref);

  const AVCodec *codec = avcodec_find_decoder(AV_CODEC_ID_H264);
  printf("codec=%p\n", (void *)codec);
  if (codec == nullptr) return 1;

  AVCodecContext *dec = avcodec_alloc_context3(codec);
  dec->flags |= AV_CODEC_FLAG_LOW_DELAY;
  dec->thread_count = 1;
  dec->thread_type = 0;
  dec->get_buffer2 = pad_get_buffer;
  if (avcodec_open2(dec, codec, nullptr) < 0) {
    printf("open2 failed\n");
    return 1;
  }
  printf("decoder open\n");

  AVFrame *frame = av_frame_alloc();
  AVPacket *pkt = av_packet_alloc();
  AVCodecParserContext *parser = av_parser_init(AV_CODEC_ID_H264);
  printf("parser=%p\n", (void *)parser);

  struct timespec t0, t1;
  clock_gettime(CLOCK_MONOTONIC, &t0);
  const unsigned char *p = data;
  long left = size;
  int frames = 0;
  while (left > 0) {
    unsigned char *out = nullptr;
    int outSize = 0;
    int used = av_parser_parse2(parser, dec, &out, &outSize, p, (int)left,
                                 AV_NOPTS_VALUE, AV_NOPTS_VALUE, 0);
    printf("parse used=%d out=%d left=%ld\n", used, outSize, left);
    if (used < 0) break;
    p += used;
    left -= used;
    if (outSize > 0) {
      av_packet_unref(pkt);
      pkt->data = out;
      pkt->size = outSize;
      printf("avctx %dx%d coded %dx%d\n", dec->width, dec->height,
             dec->coded_width, dec->coded_height);
      printf("sending size=%d data=%p\n", pkt->size, (void *)pkt->data);
      int rc = avcodec_send_packet(dec, pkt);
      printf("send rc=%d\n", rc);
      for (;;) {
        rc = avcodec_receive_frame(dec, frame);
        if (rc == AVERROR(EAGAIN) || rc == AVERROR_EOF) break;
        if (rc < 0) {
          printf("receive rc=%d\n", rc);
          break;
        }
        ++frames;
        unsigned sum = 0;
        int n = frame->linesize[0] * frame->height;
        for (int i = 0; i < n; ++i) sum = sum * 31 + frame->data[0][i];
        printf("frame %d fmt=%d %dx%d ls=%d sum=%08x\n", frames,
               frame->format, frame->width, frame->height, frame->linesize[0],
               sum);
        av_frame_unref(frame);
      }
    }
    if (used == 0 && outSize == 0) break;
  }

  clock_gettime(CLOCK_MONOTONIC, &t1);
  double ms = (t1.tv_sec - t0.tv_sec) * 1000.0 + (t1.tv_nsec - t0.tv_nsec) / 1e6;
  printf("total frames %d in %.1f ms (%.2f ms/frame)\n", frames, ms, frames ? ms / frames : 0.0);
  return 0;
}