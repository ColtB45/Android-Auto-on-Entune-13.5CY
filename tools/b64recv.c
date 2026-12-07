#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>

#define INBUF_SIZE  4096
#define OUTBUF_SIZE 8192

enum {
    CH_PAD   = 0xFD,
    CH_SPACE = 0xFE,
    CH_INVAL = 0xFF
};

/* 256-byte lookup table: 0..63 = sextet, 0xFD = '=', 0xFE = whitespace, 0xFF = invalid */
static const uint8_t B64_LUT[256] = {
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFE,0xFE,0xFF,0xFF,0xFE,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
    0xFE,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,  62,0xFF,0xFF,0xFF,  63,
      52,  53,  54,  55,  56,  57,  58,  59,  60,  61,0xFF,0xFF,0xFF,0xFD,0xFF,0xFF,
    0xFF,   0,   1,   2,   3,   4,   5,   6,   7,   8,   9,  10,  11,  12,  13,  14,
      15,  16,  17,  18,  19,  20,  21,  22,  23,  24,  25,0xFF,0xFF,0xFF,0xFF,0xFF,
    0xFF,  26,  27,  28,  29,  30,  31,  32,  33,  34,  35,  36,  37,  38,  39,  40,
      41,  42,  43,  44,  45,  46,  47,  48,  49,  50,  51,0xFF,0xFF,0xFF,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF
};

static uint32_t crc_tab[256];
static struct termios orig_tio;
static volatile sig_atomic_t tty_modified = 0;

static void init_crc32(void) {
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t c = i;
        for (int k = 0; k < 8; k++) {
            c = (c & 1) ? (0xEDB88320U ^ (c >> 1)) : (c >> 1);
        }
        crc_tab[i] = c;
    }
}

static uint32_t update_crc32(uint32_t crc, const uint8_t *buf, size_t len) {
    for (size_t i = 0; i < len; i++) {
        crc = crc_tab[(crc ^ buf[i]) & 0xFFU] ^ (crc >> 8);
    }
    return crc;
}

static void restore_tty(void) {
    if (tty_modified) {
        tcsetattr(STDIN_FILENO, TCSANOW, &orig_tio);
        tty_modified = 0;
    }
}

static void on_signal(int sig) {
    restore_tty();
    _exit(128 + sig);
}

static int flush_out(int fd, uint8_t *outbuf, size_t *out_pos, uint32_t *crc, size_t *total) {
    size_t n = *out_pos;
    if (n == 0) return 0;

    *crc = update_crc32(*crc, outbuf, n);

    size_t off = 0;
    while (off < n) {
        ssize_t w = write(fd, outbuf + off, n - off);
        if (w < 0) {
            if (errno == EINTR) continue;
            return -1;
        }
        off += (size_t)w;
    }

    *total += n;
    *out_pos = 0;
    return 0;
}

typedef struct {
    uint8_t q[4];
    int qlen;
    int pad_seen;
} dec_state_t;

static int push_b64_byte(dec_state_t *st, uint8_t c, int out_fd,
                         uint8_t *outbuf, size_t *out_pos, uint32_t *crc, size_t *total) {
    uint8_t v = B64_LUT[c];
    if (v == CH_SPACE) return 0;
    if (v == CH_INVAL) {
        fprintf(stderr, "\nERR: invalid byte 0x%02x in base64 stream\n", c);
        return -1;
    }
    if (v == CH_PAD) {
        st->pad_seen++;
        if ((st->pad_seen == 1 && st->qlen < 2) ||
            (st->pad_seen == 2 && st->qlen != 2) ||
            st->pad_seen > 2) {
            fprintf(stderr, "\nERR: malformed '=' padding\n");
            return -1;
        }
        return 0;
    }
    if (st->pad_seen > 0) {
        fprintf(stderr, "\nERR: unexpected data after '=' padding\n");
        return -1;
    }

    st->q[st->qlen++] = v;
    if (st->qlen == 4) {
        if (*out_pos > OUTBUF_SIZE - 3) {
            if (flush_out(out_fd, outbuf, out_pos, crc, total) < 0) {
                perror("\nwrite");
                return -1;
            }
        }
        uint32_t w = ((uint32_t)st->q[0] << 18) |
                     ((uint32_t)st->q[1] << 12) |
                     ((uint32_t)st->q[2] << 6)  |
                     (uint32_t)st->q[3];
        outbuf[(*out_pos)++] = (uint8_t)(w >> 16);
        outbuf[(*out_pos)++] = (uint8_t)(w >> 8);
        outbuf[(*out_pos)++] = (uint8_t)w;
        st->qlen = 0;
    }
    return 0;
}

int main(int argc, char **argv) {
    if (argc < 2) {
        fprintf(stderr, "Usage: %s <output_path> [mode_octal]\n", argv[0]);
        return 1;
    }

    mode_t mode = 0644;
    if (argc >= 3) {
        char *endp = NULL;
        long parsed = strtol(argv[2], &endp, 8);
        if (!endp || *endp != '\0' || parsed < 0 || parsed > 07777) {
            fprintf(stderr, "ERR: invalid octal mode '%s'\n", argv[2]);
            return 1;
        }
        mode = (mode_t)parsed;
    }

    int out_fd = open(argv[1], O_WRONLY | O_CREAT | O_TRUNC, mode);
    if (out_fd < 0) {
        perror("open");
        return 1;
    }

    init_crc32();

    if (isatty(STDIN_FILENO) && tcgetattr(STDIN_FILENO, &orig_tio) == 0) {
        struct termios raw = orig_tio;
        raw.c_iflag &= (tcflag_t)~(BRKINT | ICRNL | INPCK | ISTRIP | IXON);
        raw.c_lflag &= (tcflag_t)~(ECHO | ECHOE | ECHOK | ECHONL | ICANON | IEXTEN);
        raw.c_cc[VMIN]  = 1;
        raw.c_cc[VTIME] = 0;
        if (tcsetattr(STDIN_FILENO, TCSANOW, &raw) == 0) {
            tty_modified = 1;
            atexit(restore_tty);
            signal(SIGINT, on_signal);
            signal(SIGTERM, on_signal);
        }
    }

    uint8_t inbuf[INBUF_SIZE];
    uint8_t outbuf[OUTBUF_SIZE];
    size_t out_pos = 0;
    size_t total = 0;
    uint32_t crc = 0xFFFFFFFFU;
    dec_state_t st = {{0}, 0, 0};

    /* eof_state: 0=line start, 1='E', 2="EO", 3="EOF", -1=mid-line */
    int eof_state = 0;
    int eof_seen = 0;
    int failed = 0;

    if (tty_modified) {
        printf("READY: send base64, end with EOF on its own line\n");
        fflush(stdout);
    }

    while (!eof_seen && !failed) {
        ssize_t r = read(STDIN_FILENO, inbuf, sizeof(inbuf));
        if (r < 0) {
            if (errno == EINTR) continue;
            perror("\nread");
            failed = 1;
            break;
        }
        if (r == 0) break;

        for (ssize_t i = 0; i < r; i++) {
            uint8_t c = inbuf[i];

            if (eof_state >= 0) {
                if (eof_state == 0 && c == 'E') { eof_state = 1; continue; }
                if (eof_state == 1 && c == 'O') { eof_state = 2; continue; }
                if (eof_state == 2 && c == 'F') { eof_state = 3; continue; }
                if (eof_state == 3 && (c == '\n' || c == '\r' || c == ' ' || c == '\t')) {
                    eof_seen = 1;
                    break;
                }
                /* Line started with E/EO/EOF but continued with non-EOF data: replay prefix */
                static const uint8_t prefix[3] = {'E', 'O', 'F'};
                for (int p = 0; p < eof_state; p++) {
                    if (push_b64_byte(&st, prefix[p], out_fd, outbuf, &out_pos, &crc, &total) < 0) {
                        failed = 1;
                        break;
                    }
                }
                if (failed) break;
                eof_state = -1;
            }

            if (c == '\n' || c == '\r') {
                eof_state = 0;
                continue;
            }

            if (push_b64_byte(&st, c, out_fd, outbuf, &out_pos, &crc, &total) < 0) {
                failed = 1;
                break;
            }
        }
    }

    if (!failed) {
        if (st.pad_seen == 0 && st.qlen != 0) {
            fprintf(stderr, "\nERR: truncated base64 stream (%d trailing chars)\n", st.qlen);
            failed = 1;
        } else if (st.pad_seen == 1) {
            if (st.qlen != 3 || (st.q[2] & 0x03U) != 0) {
                fprintf(stderr, "\nERR: corrupted single-'=' final group\n");
                failed = 1;
            } else {
                if (out_pos > OUTBUF_SIZE - 2 && flush_out(out_fd, outbuf, &out_pos, &crc, &total) < 0) {
                    perror("\nwrite");
                    failed = 1;
                } else {
                    uint32_t w = ((uint32_t)st.q[0] << 18) | ((uint32_t)st.q[1] << 12) | ((uint32_t)st.q[2] << 6);
                    outbuf[out_pos++] = (uint8_t)(w >> 16);
                    outbuf[out_pos++] = (uint8_t)(w >> 8);
                }
            }
        } else if (st.pad_seen == 2) {
            if (st.qlen != 2 || (st.q[1] & 0x0FU) != 0) {
                fprintf(stderr, "\nERR: corrupted double-'=' final group\n");
                failed = 1;
            } else {
                if (out_pos > OUTBUF_SIZE - 1 && flush_out(out_fd, outbuf, &out_pos, &crc, &total) < 0) {
                    perror("\nwrite");
                    failed = 1;
                } else {
                    uint32_t w = ((uint32_t)st.q[0] << 18) | ((uint32_t)st.q[1] << 12);
                    outbuf[out_pos++] = (uint8_t)(w >> 16);
                }
            }
        }
    }

    if (!failed && flush_out(out_fd, outbuf, &out_pos, &crc, &total) < 0) {
        perror("\nwrite");
        failed = 1;
    }
    if (!failed && argc >= 3 && fchmod(out_fd, mode) < 0) {
        perror("\nfchmod");
        failed = 1;
    }
    if (!failed && fsync(out_fd) < 0) {
        perror("\nfsync");
        failed = 1;
    }
    if (close(out_fd) < 0) {
        perror("\nclose");
        failed = 1;
    }

    restore_tty();

    if (failed) {
        unlink(argv[1]);
        return 1;
    }

    printf("OK: %lu bytes -> %s (crc32=0x%08x)\n", (unsigned long)total, argv[1], crc ^ 0xFFFFFFFFU);
    return 0;
}
