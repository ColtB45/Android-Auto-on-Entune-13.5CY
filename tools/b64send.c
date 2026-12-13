/*
 * b64send -- pull a file off the QNX target over the serial console.
 *
 * Reads a file, deflates it with zlib, frames it as
 *
 *     "B64Z" | uint32 big-endian uncompressed length | deflate stream
 *
 * and writes that frame base64-encoded (76 columns) to stdout.  The host
 * side (tools/b64pull.py) reverses the framing.
 *
 * Usage: b64send <path>
 */
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <zlib.h>

#define CHUNK 65536

int main(int argc, char **argv) {
  if (argc < 2) {
    fprintf(stderr, "usage: b64send <path>\n");
    return 2;
  }

  int fd = open(argv[1], O_RDONLY);
  if (fd < 0) {
    perror(argv[1]);
    return 1;
  }

  unsigned char *raw = NULL;
  size_t rawLen = 0, rawCap = 0;
  for (;;) {
    if (rawLen + CHUNK > rawCap) {
      rawCap = (rawCap ? rawCap * 2 : CHUNK * 4);
      raw = realloc(raw, rawCap);
      if (raw == NULL) {
        fprintf(stderr, "out of memory\n");
        return 1;
      }
    }
    ssize_t n = read(fd, raw + rawLen, CHUNK);
    if (n < 0) {
      perror("read");
      return 1;
    }
    if (n == 0) {
      break;
    }
    rawLen += (size_t)n;
  }
  close(fd);

  uLongf compCap = compressBound((uLong)rawLen);
  unsigned char *comp = malloc(compCap);
  if (comp == NULL) {
    fprintf(stderr, "out of memory\n");
    return 1;
  }
  if (compress2(comp, &compCap, raw, (uLong)rawLen, 9) != Z_OK) {
    fprintf(stderr, "compress failed\n");
    return 1;
  }

  unsigned char *frame = malloc(8 + compCap);
  if (frame == NULL) {
    fprintf(stderr, "out of memory\n");
    return 1;
  }
  memcpy(frame, "B64Z", 4);
  frame[4] = (unsigned char)((rawLen >> 24) & 0xff);
  frame[5] = (unsigned char)((rawLen >> 16) & 0xff);
  frame[6] = (unsigned char)((rawLen >> 8) & 0xff);
  frame[7] = (unsigned char)(rawLen & 0xff);
  memcpy(frame + 8, comp, compCap);
  size_t frameLen = 8 + compCap;

  static const char kTable[] =
      "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

  int col = 0;
  size_t i = 0;
  while (i + 2 < frameLen) {
    uint32_t v = ((uint32_t)frame[i] << 16) | ((uint32_t)frame[i + 1] << 8) |
                  frame[i + 2];
    putchar(kTable[(v >> 18) & 0x3f]);
    putchar(kTable[(v >> 12) & 0x3f]);
    putchar(kTable[(v >> 6) & 0x3f]);
    putchar(kTable[v & 0x3f]);
    i += 3;
    col += 4;
    if (col >= 76) {
      putchar('\n');
      col = 0;
    }
  }
  if (i < frameLen) {
    uint32_t v = (uint32_t)frame[i] << 16;
    if (i + 1 < frameLen) {
      v |= (uint32_t)frame[i + 1] << 8;
    }
    putchar(kTable[(v >> 18) & 0x3f]);
    putchar(kTable[(v >> 12) & 0x3f]);
    putchar(i + 1 < frameLen ? kTable[(v >> 6) & 0x3f] : '=');
    putchar('=');
    col += 4;
  }
  if (col != 0) {
    putchar('\n');
  }
  printf("B64END\n");
  fflush(stdout);

  free(frame);
  free(comp);
  free(raw);
  return 0;
}