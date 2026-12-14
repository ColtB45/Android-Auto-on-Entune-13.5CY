/*
 * screen_shot - capture the 13.5CY display to a raw RGBA8888 file.
 *
 *   screen_shot /map/shot.raw [width height]
 *
 * Uses a display-manager context, a readback pixmap and screen_read_display.
 * The property ids are discovered by brute force so the tool works even
 * though our sysroot has no screen.h.
 */
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <screen/screen.h>

#define SCREEN_DISPLAY_MANAGER_CONTEXT (1 << 3)

int main(int argc, char **argv) {
  const char *path = argc > 1 ? argv[1] : "/map/shot.raw";
  int w = argc > 2 ? atoi(argv[2]) : 800;
  int h = argc > 3 ? atoi(argv[3]) : 480;
  screen_context_t ctx = 0;
  int rc;

  setvbuf(stdout, NULL, _IONBF, 0);

  int want_dm = argc > 4 ? atoi(argv[4]) : 0;
  if (want_dm) {
    rc = screen_create_context(&ctx, SCREEN_DISPLAY_MANAGER_CONTEXT);
    printf("create_context(dm) rc=%d errno=%d\n", rc, errno);
  } else {
    rc = screen_create_context(&ctx, 0);
    printf("create_context(app) rc=%d errno=%d\n", rc, errno);
  }
  if (rc != 0) return 1;

  printf("--- context int properties ---\n");
  for (int id = 1; id <= 80; ++id) {
    int v[2] = {-1, -1};
    errno = 0;
    if (screen_get_context_property_iv(ctx, id, v) == 0)
      printf("id %2d -> %d,%d\n", id, v[0], v[1]);
  }
  printf("--- context pointer properties ---\n");
  for (int id = 1; id <= 80; ++id) {
    void *v = 0;
    errno = 0;
    if (screen_get_context_property_pv(ctx, id, &v) == 0 && v)
      printf("id %2d -> %p\n", id, v);
  }

  screen_display_t disp = 0;
  int count = 0;
  for (int id = 1; id <= 80 && count == 0; ++id) {
    int v = 0;
    if (screen_get_context_property_iv(ctx, id, &v) == 0 && v == 1) {
      screen_display_t d = 0;
      if (screen_get_context_property_pv(ctx, id + 1, (void **)&d) == 0 && d) {
        count = v;
        disp = d;
        printf("display: count id %d, displays id %d -> %p\n", id, id + 1, d);
      }
    }
  }
  if (!disp) {
    printf("no display found\n");
    return 1;
  }

  screen_pixmap_t pix = 0;
  rc = screen_create_pixmap(&pix, ctx);
  printf("create_pixmap rc=%d errno=%d\n", rc, errno);
  if (rc != 0) return 1;

  printf("--- pixmap settable int ids ---\n");
  for (int id = 1; id <= 80; ++id) {
    int v[2] = {w, h};
    errno = 0;
    if (screen_set_pixmap_property_iv(pix, id, v) == 0) {
      int g[2] = {-1, -1};
      int grc = screen_get_pixmap_property_iv(pix, id, g);
      printf("id %2d set ok, get rc=%d -> %d,%d\n", id, grc, g[0], g[1]);
    }
  }

  int size[2] = {w, h};
  rc = screen_set_pixmap_property_iv(pix, SCREEN_PROPERTY_SIZE, size);
  printf("set pixmap SIZE(39) rc=%d\n", rc);
  int size40[2] = {w, h};
  rc = screen_set_pixmap_property_iv(pix, 40, size40);
  printf("set pixmap SIZE(40) rc=%d\n", rc);
  int fmt = SCREEN_FORMAT_RGBA8888;
  rc = screen_set_pixmap_property_iv(pix, SCREEN_PROPERTY_FORMAT, &fmt);
  printf("set pixmap FORMAT rc=%d\n", rc);
  int usage = argc > 5 ? (int)strtol(argv[5], NULL, 0) : (SCREEN_USAGE_READ | SCREEN_USAGE_WRITE);
  rc = screen_set_pixmap_property_iv(pix, SCREEN_PROPERTY_USAGE, &usage);
  printf("set pixmap USAGE rc=%d\n", rc);

  errno = 0;
  rc = screen_create_pixmap_buffer(pix);
  printf("create_pixmap_buffer rc=%d errno=%d\n", rc, errno);
  if (rc != 0) return 1;

  screen_buffer_t buf = 0;
  errno = 0;
  rc = screen_get_pixmap_property_pv(pix, SCREEN_PROPERTY_RENDER_BUFFERS,
                                      (void **)&buf);
  printf("get pixmap RENDER_BUFFERS rc=%d errno=%d buf=%p\n", rc, errno, buf);
  if (!buf) return 1;

  errno = 0;
  rc = screen_read_display(disp, buf, 0, NULL, 0);
  printf("read_display rc=%d errno=%d\n", rc, errno);
  if (rc != 0) return 1;

  void *ptr = 0;
  rc = screen_get_buffer_property_pv(buf, SCREEN_PROPERTY_POINTER, &ptr);
  int stride = 0;
  rc = screen_get_buffer_property_iv(buf, SCREEN_PROPERTY_STRIDE, &stride);
  int bsize[2] = {0, 0};
  rc = screen_get_buffer_property_iv(buf, SCREEN_PROPERTY_BUFFER_SIZE, bsize);
  printf("buffer ptr=%p stride=%d size=%dx%d\n", ptr, stride, bsize[0],
         bsize[1]);
  if (!ptr || stride <= 0) return 1;

  int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0666);
  if (fd < 0) {
    printf("open %s failed errno=%d\n", path, errno);
    return 1;
  }
  int bw = bsize[0] > 0 ? bsize[0] : w;
  int bh = bsize[1] > 0 ? bsize[1] : h;
  /* The panel scans out B,G,R,A even though the buffer is declared
   * SCREEN_FORMAT_RGBA8888, so swap R and B to write a true RGBA file. */
  unsigned char *row = malloc((size_t)bw * 4);
  if (row == 0) return 1;
  for (int y = 0; y < bh; ++y) {
    const unsigned char *src = (const unsigned char *)ptr + (size_t)y * stride;
    for (int x = 0; x < bw; ++x) {
      row[x * 4 + 0] = src[x * 4 + 2];
      row[x * 4 + 1] = src[x * 4 + 1];
      row[x * 4 + 2] = src[x * 4 + 0];
      row[x * 4 + 3] = src[x * 4 + 3];
    }
    if (write(fd, row, bw * 4) != bw * 4) {
      printf("write failed at row %d\n", y);
      break;
    }
  }
  free(row);
  close(fd);
  printf("wrote %s %dx%d\n", path, bw, bh);

  screen_destroy_pixmap(pix);
  screen_destroy_context(ctx);
  return 0;
}