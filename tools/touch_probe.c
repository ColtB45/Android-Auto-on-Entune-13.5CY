/*
 * touch_probe - dump QNX Screen input events delivered to a full-screen
 * window at the same z-order aa-app uses.
 *
 *   touch_probe [seconds]
 *
 * The window is 800x480 at zorder 1000000, filled with a flat colour so
 * it is obvious on the panel.  Every event is printed with its type and
 * the properties that matter for touch injection:
 *
 *   type, position, buttons, touch id, sequence id, timestamp, sym
 *
 * Tap the panel while it runs.  The output tells us whether the 13.5CY
 * delivers SCREEN_EVENT_POINTER (single touch as a mouse button) or
 * SCREEN_EVENT_MTOUCH_* (real multi-touch), and in which coordinate
 * space.
 */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include <screen/screen.h>

static const char *eventName(int t) {
  switch (t) {
    case SCREEN_EVENT_NONE: return "NONE";
    case SCREEN_EVENT_POINTER: return "POINTER";
    case SCREEN_EVENT_KEYBOARD: return "KEYBOARD";
    case SCREEN_EVENT_MTOUCH_PRETOUCH: return "MTOUCH_PRETOUCH";
    case SCREEN_EVENT_MTOUCH_TOUCH: return "MTOUCH_TOUCH";
    case SCREEN_EVENT_MTOUCH_MOVE: return "MTOUCH_MOVE";
    case SCREEN_EVENT_MTOUCH_RELEASE: return "MTOUCH_RELEASE";
    default: return "OTHER";
  }
}

int main(int argc, char **argv) {
  int seconds = argc > 1 ? atoi(argv[1]) : 30;
  int w = 800, h = 480;

  setvbuf(stdout, NULL, _IONBF, 0);

  screen_context_t ctx = 0;
  if (screen_create_context(&ctx, SCREEN_APPLICATION_CONTEXT) != 0) {
    printf("create_context errno=%d\n", errno);
    return 1;
  }

  screen_display_t disp = 0;
  int dcount = 0;
  screen_get_context_property_iv(ctx, SCREEN_PROPERTY_DISPLAY_COUNT, &dcount);
  screen_get_context_property_pv(ctx, SCREEN_PROPERTY_DISPLAYS,
                                  (void **)&disp);
  printf("displays=%d disp=%p\n", dcount, (void *)disp);

  screen_window_t win = 0;
  if (screen_create_window(&win, ctx) != 0) {
    printf("create_window errno=%d\n", errno);
    return 1;
  }

  int size[2] = {w, h};
  int pos[2] = {0, 0};
  int fmt = SCREEN_FORMAT_RGBA8888;
  int usage = SCREEN_USAGE_WRITE | SCREEN_USAGE_NATIVE;
  int zorder = 1000000;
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
    printf("create_window_buffers errno=%d\n", errno);
    return 1;
  }

  screen_buffer_t bufs[2] = {0, 0};
  screen_get_window_property_pv(win, SCREEN_PROPERTY_RENDER_BUFFERS,
                                 (void **)bufs);

  for (int i = 0; i < 2; ++i) {
    if (bufs[i] == 0) continue;
    void *ptr = 0;
    int stride = 0;
    screen_get_buffer_property_pv(bufs[i], SCREEN_PROPERTY_POINTER, &ptr);
    screen_get_buffer_property_iv(bufs[i], SCREEN_PROPERTY_STRIDE, &stride);
    if (ptr == 0 || stride < w * 4) continue;
    for (int y = 0; y < h; ++y) {
      unsigned char *row = (unsigned char *)ptr + (size_t)y * stride;
      for (int x = 0; x < w; ++x) {
        unsigned char *p = row + (size_t)x * 4;
        p[0] = 0x20;
        p[1] = 0x30;
        p[2] = 0x40;
        p[3] = 0xFF;
      }
    }
  }

  screen_set_window_property_iv(win, SCREEN_PROPERTY_VISIBLE, &vis);

  int rect[4] = {0, 0, w, h};
  screen_post_window(win, bufs[0], 1, rect, 0);

  screen_event_t ev = 0;
  if (screen_create_event(&ev) != 0) {
    printf("create_event errno=%d\n", errno);
    return 1;
  }

  printf("listening for %d s - tap the panel now\n", seconds);

  struct timespec start, now;
  clock_gettime(CLOCK_MONOTONIC, &start);
  int count = 0;

  for (;;) {
    clock_gettime(CLOCK_MONOTONIC, &now);
    double elapsed = (now.tv_sec - start.tv_sec) +
                     (now.tv_nsec - start.tv_nsec) / 1e9;
    if (elapsed >= seconds) break;

    errno = 0;
    int rc = screen_get_event(ctx, ev, 100000000ULL); /* 100 ms */
    if (rc != 0) {
      if (errno != EAGAIN && errno != ETIMEDOUT && errno != EINTR) {
        printf("get_event rc=%d errno=%d\n", rc, errno);
        break;
      }
      continue;
    }

    int type = -1;
    screen_get_event_property_iv(ev, SCREEN_PROPERTY_TYPE, &type);
    if (type == SCREEN_EVENT_NONE) continue;

    int p[2] = {-1, -1};
    int buttons = -1, touchId = -1, seq = -1, sym = -1, flags = -1;
    long long ts = -1;
    screen_get_event_property_iv(ev, SCREEN_PROPERTY_POSITION, p);
    screen_get_event_property_iv(ev, SCREEN_PROPERTY_BUTTONS, &buttons);
    screen_get_event_property_iv(ev, SCREEN_PROPERTY_TOUCH_ID, &touchId);
    screen_get_event_property_iv(ev, SCREEN_PROPERTY_SEQUENCE_ID, &seq);
    screen_get_event_property_iv(ev, SCREEN_PROPERTY_SYM, &sym);
    screen_get_event_property_iv(ev, SCREEN_PROPERTY_FLAGS, &flags);
    screen_get_event_property_iv(ev, SCREEN_PROPERTY_TIMESTAMP, (int *)&ts);

    printf("ev %-16s type=%3d pos=(%4d,%4d) btn=%d touch=%d seq=%d sym=%d "
           "flags=0x%x ts=%lld\n",
           eventName(type), type, p[0], p[1], buttons, touchId, seq, sym,
           flags, ts);
    ++count;
  }

  printf("done, %d events\n", count);

  screen_destroy_event(ev);
  screen_destroy_window(win);
  screen_destroy_context(ctx);
  return 0;
}