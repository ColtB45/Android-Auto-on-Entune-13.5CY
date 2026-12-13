/*
 * video_test - decode /map/video.h264 with the same FFmpeg + QNX Screen
 * path aa-app uses, without needing a phone attached.
 *
 *   video_test [file] [delay_ms]
 *
 * Every decoded frame is posted to an 800x480 window at zorder 1000000
 * (above Entune's HMI layer).  The last frame stays on screen for
 * `delay_ms` milliseconds so it can be inspected / captured.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "screen_video.h"

int main(int argc, char **argv) {
  const char *path = argc > 1 ? argv[1] : "/map/video.h264";
  int delayMs = argc > 2 ? atoi(argv[2]) : 3000;

  setvbuf(stdout, NULL, _IONBF, 0);

  FILE *f = fopen(path, "rb");
  if (f == nullptr) {
    printf("cannot open %s\n", path);
    return 1;
  }
  fseek(f, 0, SEEK_END);
  long size = ftell(f);
  fseek(f, 0, SEEK_SET);
  printf("input %s: %ld bytes\n", path, size);
  if (size <= 0) {
    fclose(f);
    return 1;
  }

  unsigned char *data = (unsigned char *)malloc((size_t)size);
  if (data == nullptr || fread(data, 1, (size_t)size, f) != (size_t)size) {
    printf("read failed\n");
    fclose(f);
    return 1;
  }
  fclose(f);

  aa::ScreenVideo video;
  if (!video.init(800, 480)) {
    printf("video init failed\n");
    return 1;
  }

  video.feed(data, (size_t)size);
  printf("decoded %d frames\n", video.frames());

  usleep((useconds_t)delayMs * 1000);
  video.shutdown();
  free(data);
  printf("done\n");
  return 0;
}