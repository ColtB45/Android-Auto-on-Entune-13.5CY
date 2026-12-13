/*
 * screen_probe - validate the QNX Screen ABI constants used by aa-app.
 *
 * Runs on the 13.5CY.  Creates a top-level 800x480 RGBA8888 window, paints
 * a test pattern, posts it, then reports which property ids the target's
 * libscreen accepts and whether the values round-trip.
 *
 *   screen_probe            paint for 10 seconds, print the id map
 *   screen_probe 60         paint for 60 seconds
 */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <screen/screen.h>

static const char *prop_name(int id) {
  switch (id) {
    case SCREEN_PROPERTY_BUFFER_SIZE: return "BUFFER_SIZE";
    case SCREEN_PROPERTY_FORMAT: return "FORMAT";
    case SCREEN_PROPERTY_POINTER: return "POINTER";
    case SCREEN_PROPERTY_POSITION: return "POSITION";
    case SCREEN_PROPERTY_RENDER_BUFFERS: return "RENDER_BUFFERS";
    case SCREEN_PROPERTY_SIZE: return "SIZE";
    case SCREEN_PROPERTY_STRIDE: return "STRIDE";
    case SCREEN_PROPERTY_USAGE: return "USAGE";
    case SCREEN_PROPERTY_VISIBLE: return "VISIBLE";
    case SCREEN_PROPERTY_ZORDER: return "ZORDER";
    case SCREEN_PROPERTY_ID_STRING: return "ID_STRING";
    case SCREEN_PROPERTY_DISPLAY: return "DISPLAY";
    case SCREEN_PROPERTY_SWAP_INTERVAL: return "SWAP_INTERVAL";
    case SCREEN_PROPERTY_GLOBAL_ALPHA: return "GLOBAL_ALPHA";
    default: return "";
  }
}

int main(int argc, char **argv) {
  int seconds = argc > 1 ? atoi(argv[1]) : 10;
  screen_context_t ctx = 0;
  screen_window_t win = 0;
  screen_buffer_t buf = 0;
  int rc;

  setvbuf(stdout, NULL, _IONBF, 0);

  rc = screen_create_context(&ctx, SCREEN_APPLICATION_CONTEXT);
  printf("create_context rc=%d\n", rc);
  if (rc != 0) return 1;

  rc = screen_create_window(&win, ctx);
  printf("create_window rc=%d\n", rc);
  if (rc != 0) return 1;

  int size[2] = {800, 480};
  rc = screen_set_window_property_iv(win, SCREEN_PROPERTY_SIZE, size);
  printf("set SIZE(40)=[800,480] rc=%d\n", rc);

  int pos[2] = {0, 0};
  rc = screen_set_window_property_iv(win, SCREEN_PROPERTY_POSITION, pos);
  printf("set POSITION(35) rc=%d\n", rc);

  int fmt = SCREEN_FORMAT_RGBA8888;
  rc = screen_set_window_property_iv(win, SCREEN_PROPERTY_FORMAT, &fmt);
  printf("set FORMAT(14)=RGBA8888 rc=%d\n", rc);

  int usage = SCREEN_USAGE_WRITE | SCREEN_USAGE_NATIVE;
  rc = screen_set_window_property_iv(win, SCREEN_PROPERTY_USAGE, &usage);
  printf("set USAGE(48)=0x%x rc=%d\n", usage, rc);

  int z = argc > 2 ? atoi(argv[2]) : 2000;
  rc = screen_set_window_property_iv(win, SCREEN_PROPERTY_ZORDER, &z);
  printf("set ZORDER(54)=%d rc=%d\n", z, rc);

  /* Attach the window to the default display explicitly. */
  int dcount = 0;
  screen_display_t disp = 0;
  if (screen_get_context_property_iv(ctx, SCREEN_PROPERTY_DISPLAY_COUNT,
                                      &dcount) == 0 &&
      dcount > 0) {
    screen_get_context_property_pv(ctx, SCREEN_PROPERTY_DISPLAYS,
                                    (void **)&disp);
    printf("display count=%d disp=%p\n", dcount, (void *)disp);
    if (disp) {
      rc = screen_set_window_property_pv(win, SCREEN_PROPERTY_DISPLAY,
                                          (void **)&disp);
      printf("set DISPLAY(11) rc=%d\n", rc);
    }
  }

  errno = 0;
  rc = screen_create_window_buffers(win, 2);
  printf("create_window_buffers(2) rc=%d errno=%d\n", rc, errno);
  if (rc != 0) return 1;

  /* Read-only properties: find them by brute force. */
  printf("--- window ids returning a pointer (get pv) ---\n");
  for (int id = 1; id <= 80; ++id) {
    void *v = 0;
    errno = 0;
    rc = screen_get_window_property_pv(win, id, &v);
    if (rc == 0 && v) printf("id %2d -> %p %s\n", id, v, prop_name(id));
  }

  screen_buffer_t bufs[2] = {0, 0};
  errno = 0;
  rc = screen_get_window_property_pv(win, SCREEN_PROPERTY_RENDER_BUFFERS,
                                      (void **)bufs);
  printf("get RENDER_BUFFERS(37) rc=%d errno=%d buf0=%p buf1=%p\n", rc, errno,
         bufs[0], bufs[1]);
  if (rc != 0 || !bufs[0]) return 1;
  buf = bufs[0];

  printf("--- buffer ids returning a pointer (get pv) ---\n");
  for (int id = 1; id <= 80; ++id) {
    void *v = 0;
    errno = 0;
    rc = screen_get_buffer_property_pv(buf, id, &v);
    if (rc == 0 && v) printf("id %2d -> %p %s\n", id, v, prop_name(id));
  }

  printf("--- buffer ids returning ints (get iv) ---\n");
  for (int id = 1; id <= 80; ++id) {
    int v[2] = {-1, -1};
    errno = 0;
    rc = screen_get_buffer_property_iv(buf, id, v);
    if (rc == 0) printf("id %2d -> %d,%d %s\n", id, v[0], v[1], prop_name(id));
  }

  void *ptr = 0;
  errno = 0;
  rc = screen_get_buffer_property_pv(buf, SCREEN_PROPERTY_POINTER, &ptr);
  printf("get buffer POINTER(34) rc=%d errno=%d ptr=%p\n", rc, errno, ptr);

  int stride = 0;
  errno = 0;
  rc = screen_get_buffer_property_iv(buf, SCREEN_PROPERTY_STRIDE, &stride);
  printf("get buffer STRIDE(44) rc=%d errno=%d stride=%d\n", rc, errno, stride);

  int bsize[2] = {0, 0};
  errno = 0;
  rc = screen_get_buffer_property_iv(buf, SCREEN_PROPERTY_BUFFER_SIZE, bsize);
  printf("get buffer BUFFER_SIZE(5) rc=%d errno=%d size=%dx%d\n", rc, errno,
         bsize[0], bsize[1]);

  printf("--- window ids returning ints (get iv) ---\n");
  for (int id = 1; id <= 80; ++id) {
    int v[2] = {-1, -1};
    errno = 0;
    rc = screen_get_window_property_iv(win, id, v);
    if (rc == 0) printf("id %2d -> %d,%d %s\n", id, v[0], v[1], prop_name(id));
  }

  int wsize[2] = {0, 0};
  rc = screen_get_window_property_iv(win, SCREEN_PROPERTY_SIZE, wsize);
  printf("get window SIZE(39) rc=%d size=%dx%d\n", rc, wsize[0], wsize[1]);

  int wfmt = 0;
  rc = screen_get_window_property_iv(win, SCREEN_PROPERTY_FORMAT, &wfmt);
  printf("get window FORMAT(14) rc=%d fmt=%d\n", rc, wfmt);

  int wz = 0;
  rc = screen_get_window_property_iv(win, SCREEN_PROPERTY_ZORDER, &wz);
  printf("get window ZORDER(54) rc=%d z=%d\n", rc, wz);

  int wvis = 0;
  rc = screen_get_window_property_iv(win, SCREEN_PROPERTY_VISIBLE, &wvis);
  printf("get window VISIBLE(51) rc=%d vis=%d\n", rc, wvis);

  /* Show the window only after the buffers exist. */
  int vis = 1;
  rc = screen_set_window_property_iv(win, SCREEN_PROPERTY_VISIBLE, &vis);
  printf("set VISIBLE(51)=1 rc=%d\n", rc);

  if (!ptr || stride <= 0 || bsize[0] <= 0) {
    printf("no writable buffer\n");
    return 1;
  }

  /* Paint: magenta background, white border, green bar across the middle. */
  uint32_t *px = (uint32_t *)ptr;
  int w = bsize[0], h = bsize[1];
  int s = stride / 4;
  printf("paint start ptr=%p w=%d h=%d s=%d\n", (void *)px, w, h, s);
  px[0] = 0xFFFF00FFu;
  printf("first pixel ok\n");
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      uint32_t c = 0xFFFF00FFu; /* RGBA magenta */
      if (x < 8 || y < 8 || x >= w - 8 || y >= h - 8) c = 0xFFFFFFFFu;
      if (y >= h / 2 - 40 && y < h / 2 + 40) c = 0xFF00FF00u;
      px[y * s + x] = c;
    }
  }

  int rect[4] = {0, 0, w, h};
  errno = 0;
  rc = screen_post_window(win, buf, 1, rect, 0);
  printf("post_window rc=%d errno=%d\n", rc, errno);

  printf("painted %dx%d stride=%d for %d s\n", w, h, stride, seconds);
  sleep(seconds);

  screen_destroy_window(win);
  screen_destroy_context(ctx);
  printf("done\n");
  return 0;
}