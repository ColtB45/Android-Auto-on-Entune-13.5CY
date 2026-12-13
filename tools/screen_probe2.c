/*
 * screen_probe2 - figure out why a posted window does not appear on the
 * 13.5CY panel.
 *
 *   screen_probe2 <seconds> <zorder>
 *
 * Steps:
 *   1. dump the display's int/pointer/string properties
 *   2. create an 800x480 RGBA window, paint a test pattern, post it
 *   3. read the window back through the compositor (screen_read_window)
 *      and report the pixel values, proving the server accepted the frame
 *   4. dump the window's properties after the post
 *   5. sleep so the panel can be inspected / captured
 */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <screen/screen.h>

static void dump_display(screen_display_t d) {
  printf("--- display int properties ---\n");
  for (int id = 1; id <= 80; ++id) {
    int v[4] = {-1, -1, -1, -1};
    errno = 0;
    if (screen_get_display_property_iv(d, id, v) == 0)
      printf("id %2d -> %d,%d,%d,%d\n", id, v[0], v[1], v[2], v[3]);
  }
  printf("--- display pointer properties ---\n");
  for (int id = 1; id <= 80; ++id) {
    void *v = 0;
    errno = 0;
    if (screen_get_display_property_pv(d, id, &v) == 0 && v)
      printf("id %2d -> %p\n", id, v);
  }
  printf("--- display string properties ---\n");
  for (int id = 1; id <= 80; ++id) {
    char s[128];
    memset(s, 0, sizeof(s));
    errno = 0;
    if (screen_get_display_property_cv(d, id, sizeof(s), s) == 0 && s[0])
      printf("id %2d -> \"%s\"\n", id, s);
  }
}

int main(int argc, char **argv) {
  int seconds = argc > 1 ? atoi(argv[1]) : 20;
  int zorder = argc > 2 ? atoi(argv[2]) : 2000;
  screen_context_t ctx = 0;
  screen_window_t win = 0;
  int rc;

  setvbuf(stdout, NULL, _IONBF, 0);

  rc = screen_create_context(&ctx, SCREEN_APPLICATION_CONTEXT);
  printf("create_context rc=%d\n", rc);
  if (rc != 0) return 1;

  int dcount = 0;
  screen_display_t disp = 0;
  screen_get_context_property_iv(ctx, SCREEN_PROPERTY_DISPLAY_COUNT, &dcount);
  screen_get_context_property_pv(ctx, SCREEN_PROPERTY_DISPLAYS,
                                   (void **)&disp);
  printf("display count=%d disp=%p\n", dcount, (void *)disp);
  if (disp) dump_display(disp);

  rc = screen_create_window(&win, ctx);
  printf("create_window rc=%d\n", rc);
  if (rc != 0) return 1;

  int size[2] = {800, 480};
  printf("set SIZE(40) rc=%d\n",
         screen_set_window_property_iv(win, SCREEN_PROPERTY_SIZE, size));
  int pos[2] = {0, 0};
  printf("set POSITION(35) rc=%d\n",
         screen_set_window_property_iv(win, SCREEN_PROPERTY_POSITION, pos));
  int fmt = SCREEN_FORMAT_RGBA8888;
  printf("set FORMAT(14) rc=%d\n",
         screen_set_window_property_iv(win, SCREEN_PROPERTY_FORMAT, &fmt));
  int usage = argc > 3 ? (int)strtol(argv[3], NULL, 0)
                       : (SCREEN_USAGE_WRITE | SCREEN_USAGE_NATIVE);
  printf("set USAGE(48)=0x%x rc=%d\n", usage,
         screen_set_window_property_iv(win, SCREEN_PROPERTY_USAGE, &usage));
  printf("set ZORDER(54)=%d rc=%d\n", zorder,
         screen_set_window_property_iv(win, SCREEN_PROPERTY_ZORDER, &zorder));
  if (disp)
    printf("set DISPLAY(11) rc=%d\n",
           screen_set_window_property_pv(win, SCREEN_PROPERTY_DISPLAY,
                                           (void **)&disp));

  errno = 0;
  rc = screen_create_window_buffers(win, 2);
  printf("create_window_buffers(2) rc=%d errno=%d\n", rc, errno);
  if (rc != 0) return 1;

  screen_buffer_t bufs[2] = {0, 0};
  screen_get_window_property_pv(win, SCREEN_PROPERTY_RENDER_BUFFERS,
                                  (void **)bufs);
  printf("render buffers %p %p\n", (void *)bufs[0], (void *)bufs[1]);
  if (!bufs[0]) return 1;

  void *ptr = 0;
  screen_get_buffer_property_pv(bufs[0], SCREEN_PROPERTY_POINTER, &ptr);
  int stride = 0;
  screen_get_buffer_property_iv(bufs[0], SCREEN_PROPERTY_STRIDE, &stride);
  printf("buffer ptr=%p stride=%d\n", ptr, stride);
  if (!ptr || stride <= 0) return 1;

  uint32_t *px = (uint32_t *)ptr;
  int s = stride / 4;
  for (int y = 0; y < 480; ++y) {
    for (int x = 0; x < 800; ++x) {
      uint32_t c = 0xFFFF00FFu; /* magenta */
      if (x < 8 || y < 8 || x >= 792 || y >= 472) c = 0xFFFFFFFFu;
      if (y >= 200 && y < 280) c = 0xFF00FF00u; /* green bar */
      px[y * s + x] = c;
    }
  }

  int vis = 1;
  printf("set VISIBLE(51)=1 rc=%d\n",
         screen_set_window_property_iv(win, SCREEN_PROPERTY_VISIBLE, &vis));

  int rect[4] = {0, 0, 800, 480};
  errno = 0;
  rc = screen_post_window(win, bufs[0], 1, rect, 0);
  printf("post_window rc=%d errno=%d\n", rc, errno);
  errno = 0;
  rc = screen_flush_context(ctx, 0);
  printf("flush_context rc=%d errno=%d\n", rc, errno);

  screen_display_t wdisp = 0;
  screen_get_window_property_pv(win, SCREEN_PROPERTY_DISPLAY, (void **)&wdisp);
  printf("window DISPLAY=%p ctx DISPLAY=%p match=%d\n", (void *)wdisp,
         (void *)disp, wdisp == disp);

  printf("--- window pointer properties after post ---\n");
  for (int id = 1; id <= 80; ++id) {
    void *v = 0;
    errno = 0;
    if (screen_get_window_property_pv(win, id, &v) == 0 && v)
      printf("id %2d -> %p\n", id, v);
  }
  printf("--- window string properties after post ---\n");
  for (int id = 1; id <= 80; ++id) {
    char s[128];
    memset(s, 0, sizeof(s));
    errno = 0;
    if (screen_get_window_property_cv(win, id, sizeof(s), s) == 0 && s[0])
      printf("id %2d -> \"%s\"\n", id, s);
  }
  printf("--- window int properties after post ---\n");
  for (int id = 1; id <= 80; ++id) {
    int v[4] = {-1, -1, -1, -1};
    errno = 0;
    if (screen_get_window_property_iv(win, id, v) == 0)
      printf("id %2d -> %d,%d,%d,%d\n", id, v[0], v[1], v[2], v[3]);
  }

  /* Read the window back through the compositor. */
  screen_pixmap_t pix = 0;
  if (screen_create_pixmap(&pix, ctx) == 0) {
    int psize[2] = {800, 480};
    screen_set_pixmap_property_iv(pix, 5, psize);
    int pfmt = SCREEN_FORMAT_RGBA8888;
    screen_set_pixmap_property_iv(pix, SCREEN_PROPERTY_FORMAT, &pfmt);
    int pusage = SCREEN_USAGE_READ | SCREEN_USAGE_WRITE;
    screen_set_pixmap_property_iv(pix, SCREEN_PROPERTY_USAGE, &pusage);
    errno = 0;
    rc = screen_create_pixmap_buffer(pix);
    printf("readback pixmap buffer rc=%d errno=%d\n", rc, errno);
    if (rc == 0) {
      screen_buffer_t rbuf = 0;
      screen_get_pixmap_property_pv(pix, SCREEN_PROPERTY_RENDER_BUFFERS,
                                     (void **)&rbuf);
      errno = 0;
      rc = screen_read_window(win, rbuf, 0, NULL, 0);
      printf("read_window rc=%d errno=%d\n", rc, errno);
      if (rc == 0) {
        void *rp = 0;
        int rs = 0;
        screen_get_buffer_property_pv(rbuf, SCREEN_PROPERTY_POINTER, &rp);
        screen_get_buffer_property_iv(rbuf, SCREEN_PROPERTY_STRIDE, &rs);
        printf("readback ptr=%p stride=%d\n", rp, rs);
        if (rp && rs > 0) {
          uint32_t *r = (uint32_t *)rp;
          int rs4 = rs / 4;
          printf("px(0,0)=%08x px(400,240)=%08x px(400,10)=%08x\n",
                 r[0], r[240 * rs4 + 400], r[10 * rs4 + 400]);
        }
      }
    }
    screen_destroy_pixmap(pix);
  }

  printf("painted for %d s (zorder %d)\n", seconds, zorder);
  sleep(seconds);
  screen_destroy_window(win);
  screen_destroy_context(ctx);
  printf("done\n");
  return 0;
}