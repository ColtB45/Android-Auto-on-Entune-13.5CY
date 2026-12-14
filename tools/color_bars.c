/*
 * color_bars - paint known colours into a QNX Screen window so the real
 * panel output can be compared with the buffer contents.
 *
 *   color_bars [seconds] [format]
 *
 * Six vertical bars, left to right, written in memory order R,G,B,A:
 *
 *   red   (255,  0,  0)   green (  0,255,  0)   blue  (  0,  0,255)
 *   white (255,255,255)   yellow(255,255,  0)   cyan  (  0,255,255)
 *
 * The window is 800x480 at zorder 1000000, the same as aa-app.  The tool
 * also reads the display's SCREEN_PROPERTY_FORMAT and prints the buffer
 * stride, then reads its own window back through a display-manager
 * context so the two paths can be compared.
 *
 * If the panel shows red/green/blue in that order the byte order is right.
 * If it shows blue/green/red the panel wants B,G,R,A.
 */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <screen/screen.h>

#define DM_CONTEXT (1 << 3)

static void fill(unsigned char *base, int stride, int w, int h,
                 const unsigned char bars[6][4]) {
  for (int y = 0; y < h; ++y) {
    unsigned char *row = base + (size_t)y * stride;
    for (int x = 0; x < w; ++x) {
      const unsigned char *c = bars[(x * 6) / w];
      unsigned char *p = row + (size_t)x * 4;
      p[0] = c[0];
      p[1] = c[1];
      p[2] = c[2];
      p[3] = c[3];
    }
  }
}

int main(int argc, char **argv) {
  int seconds = argc > 1 ? atoi(argv[1]) : 20;
  int format = argc > 2 ? atoi(argv[2]) : SCREEN_FORMAT_RGBA8888;
  int w = 800, h = 480;

  static const unsigned char bars[6][4] = {
      {255, 0, 0, 255},   {0, 255, 0, 255},   {0, 0, 255, 255},
      {255, 255, 255, 255}, {255, 255, 0, 255}, {0, 255, 255, 255},
  };

  setvbuf(stdout, NULL, _IONBF, 0);

  screen_context_t ctx = 0;
  if (screen_create_context(&ctx, SCREEN_APPLICATION_CONTEXT) != 0) {
    printf("create_context rc=%d errno=%d\n", -1, errno);
    return 1;
  }

  screen_display_t disp = 0;
  int dcount = 0;
  screen_get_context_property_iv(ctx, SCREEN_PROPERTY_DISPLAY_COUNT, &dcount);
  screen_get_context_property_pv(ctx, SCREEN_PROPERTY_DISPLAYS, (void **)&disp);
  printf("displays=%d disp=%p\n", dcount, (void *)disp);

  int dispFmt = -1, dispW = -1, dispH = -1;
  errno = 0;
  int rc = screen_get_display_property_iv(disp, SCREEN_PROPERTY_FORMAT, &dispFmt);
  printf("display FORMAT rc=%d errno=%d -> %d\n", rc, errno, dispFmt);
  {
    int dsize[2] = {-1, -1};
    screen_get_display_property_iv(disp, SCREEN_PROPERTY_SIZE, dsize);
    dispW = dsize[0];
    dispH = dsize[1];
  }
  printf("display %dx%d\n", dispW, dispH);

  screen_window_t win = 0;
  if (screen_create_window(&win, ctx) != 0) {
    printf("create_window errno=%d\n", errno);
    return 1;
  }

  int size[2] = {w, h};
  int pos[2] = {0, 0};
  int usage = SCREEN_USAGE_WRITE | SCREEN_USAGE_NATIVE;
  int zorder = 1000000;
  int vis = 1;
  screen_set_window_property_iv(win, SCREEN_PROPERTY_SIZE, size);
  screen_set_window_property_iv(win, SCREEN_PROPERTY_POSITION, pos);
  screen_set_window_property_iv(win, SCREEN_PROPERTY_FORMAT, &format);
  screen_set_window_property_iv(win, SCREEN_PROPERTY_USAGE, &usage);
  screen_set_window_property_iv(win, SCREEN_PROPERTY_ZORDER, &zorder);
  screen_set_window_property_pv(win, SCREEN_PROPERTY_DISPLAY, (void **)&disp);

  errno = 0;
  rc = screen_create_window_buffers(win, 2);
  printf("create_window_buffers rc=%d errno=%d\n", rc, errno);
  if (rc != 0) return 1;

  screen_buffer_t bufs[2] = {0, 0};
  screen_get_window_property_pv(win, SCREEN_PROPERTY_RENDER_BUFFERS,
                                 (void **)bufs);

  int gotFmt = -1;
  screen_get_window_property_iv(win, SCREEN_PROPERTY_FORMAT, &gotFmt);
  printf("window FORMAT -> %d (requested %d)\n", gotFmt, format);

  for (int i = 0; i < 2; ++i) {
    if (bufs[i] == 0) continue;
    void *ptr = 0;
    int stride = 0, bsize = 0;
    screen_get_buffer_property_pv(bufs[i], SCREEN_PROPERTY_POINTER, &ptr);
    screen_get_buffer_property_iv(bufs[i], SCREEN_PROPERTY_STRIDE, &stride);
    screen_get_buffer_property_iv(bufs[i], SCREEN_PROPERTY_BUFFER_SIZE,
                                   &bsize);
    printf("buffer %d ptr=%p stride=%d size=%d\n", i, ptr, stride, bsize);
    if (ptr != 0 && stride >= w * 4) fill((unsigned char *)ptr, stride, w, h, bars);
  }

  screen_set_window_property_iv(win, SCREEN_PROPERTY_VISIBLE, &vis);

  int rect[4] = {0, 0, w, h};
  errno = 0;
  rc = screen_post_window(win, bufs[0], 1, rect, 0);
  printf("post_window rc=%d errno=%d\n", rc, errno);

  /* Read our own window back through a display-manager context. */
  screen_context_t dm = 0;
  if (screen_create_context(&dm, DM_CONTEXT) == 0) {
    screen_pixmap_t pm = 0;
    if (screen_create_pixmap(&pm, dm) == 0) {
      int psize[2] = {w, h};
      int pfmt = SCREEN_FORMAT_RGBA8888;
      int pusage = SCREEN_USAGE_READ | SCREEN_USAGE_NATIVE;
      screen_set_pixmap_property_iv(pm, SCREEN_PROPERTY_SIZE, psize);
      screen_set_pixmap_property_iv(pm, SCREEN_PROPERTY_FORMAT, &pfmt);
      screen_set_pixmap_property_iv(pm, SCREEN_PROPERTY_USAGE, &pusage);
      if (screen_create_pixmap_buffer(pm) == 0) {
        screen_buffer_t pb = 0;
        screen_get_pixmap_property_pv(pm, SCREEN_PROPERTY_RENDER_BUFFERS,
                                       (void **)&pb);
        errno = 0;
        rc = screen_read_display(disp, pb, 0, NULL, 0);
        printf("read_display rc=%d errno=%d\n", rc, errno);
        if (rc == 0) {
          void *pp = 0;
          int pstride = 0;
          screen_get_buffer_property_pv(pb, SCREEN_PROPERTY_POINTER, &pp);
          screen_get_buffer_property_iv(pb, SCREEN_PROPERTY_STRIDE, &pstride);
          printf("readback ptr=%p stride=%d\n", pp, pstride);
          if (pp != 0) {
            unsigned char *row = (unsigned char *)pp + (size_t)240 * pstride;
            for (int b = 0; b < 6; ++b) {
              int x = (b * w) / 6 + w / 12;
              unsigned char *p = row + (size_t)x * 4;
              printf("readback bar %d at x=%d: %02x %02x %02x %02x\n", b, x,
                     p[0], p[1], p[2], p[3]);
            }
          }
        }
      }
      screen_destroy_pixmap(pm);
    }
    screen_destroy_context(dm);
  } else {
    printf("dm context failed errno=%d\n", errno);
  }

  printf("bars on screen for %d s\n", seconds);
  sleep(seconds);

  screen_destroy_window(win);
  screen_destroy_context(ctx);
  printf("done\n");
  return 0;
}