/*
 * screen_matrix - find a (format, usage, buffer count) combination that
 * screen_create_window_buffers accepts on the 13.5CY.
 */
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include <screen/screen.h>

static int try_combo(screen_context_t ctx, int fmt, int usage, int count) {
  screen_window_t win = 0;
  int rc = screen_create_window(&win, ctx);
  if (rc != 0) return -1000 - errno;

  int size[2] = {800, 480};
  screen_set_window_property_iv(win, SCREEN_PROPERTY_SIZE, size);
  int pos[2] = {0, 0};
  screen_set_window_property_iv(win, SCREEN_PROPERTY_POSITION, pos);
  if (fmt >= 0) screen_set_window_property_iv(win, SCREEN_PROPERTY_FORMAT, &fmt);
  int u = usage;
  screen_set_window_property_iv(win, SCREEN_PROPERTY_USAGE, &u);
  int z = 2000;
  screen_set_window_property_iv(win, SCREEN_PROPERTY_ZORDER, &z);

  errno = 0;
  rc = screen_create_window_buffers(win, count);
  int e = errno;
  screen_destroy_window(win);
  return rc == 0 ? 0 : e;
}

int main(void) {
  screen_context_t ctx = 0;
  setvbuf(stdout, NULL, _IONBF, 0);
  if (screen_create_context(&ctx, SCREEN_APPLICATION_CONTEXT) != 0) {
    printf("context failed\n");
    return 1;
  }

  static const int formats[] = {-1, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16};
  static const int usages[] = {0x0, 0x1, 0x2, 0x4, 0x8, 0xC, 0xF, 0x1F, 0x3, 0x5};
  static const int counts[] = {1, 2, 3};

  for (unsigned fi = 0; fi < sizeof(formats) / sizeof(formats[0]); ++fi) {
    for (unsigned ui = 0; ui < sizeof(usages) / sizeof(usages[0]); ++ui) {
      int r = try_combo(ctx, formats[fi], usages[ui], 2);
      if (r == 0)
        printf("OK fmt=%d usage=0x%x count=2\n", formats[fi], usages[ui]);
    }
  }
  printf("--- counts with fmt=8 usage=0xc ---\n");
  for (unsigned ci = 0; ci < sizeof(counts) / sizeof(counts[0]); ++ci) {
    int r = try_combo(ctx, 8, 0xC, counts[ci]);
    printf("count=%d -> %s (errno %d)\n", counts[ci], r == 0 ? "OK" : "fail", r);
  }

  screen_destroy_context(ctx);
  return 0;
}