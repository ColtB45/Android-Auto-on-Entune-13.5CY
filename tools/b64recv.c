#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <termios.h>
#include <unistd.h>

#define INBUF_SIZE       4096
#define OUTBUF_SIZE      8192
#define MAX_INFLATE_SIZE (64U * 1024U * 1024U)

enum {
    CH_PAD   = 0xFD,
    CH_SPACE = 0xFE,
    CH_INVAL = 0xFF
};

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
    uint32_t i;
    int k;
    for (i = 0; i < 256; i++) {
        uint32_t c = i;
        for (k = 0; k < 8; k++) {
            c = (c & 1U) ? (0xEDB88320U ^ (c >> 1)) : (c >> 1);
        }
        crc_tab[i] = c;
    }
}

static uint32_t update_crc32(uint32_t crc, const uint8_t *buf, size_t len) {
    size_t i;
    for (i = 0; i < len; i++) {
        crc = crc_tab[(crc ^ buf[i]) & 0xFFU] ^ (crc >> 8);
    }
    return crc;
}

static uint32_t adler32_calc(const uint8_t *buf, size_t len) {
    uint32_t s1 = 1, s2 = 0;
    size_t i = 0;
    while (i < len) {
        size_t chunk = len - i;
        size_t j;
        if (chunk > 5552) chunk = 5552;
        for (j = 0; j < chunk; j++, i++) {
            s1 += buf[i];
            s2 += s1;
        }
        s1 %= 65521U;
        s2 %= 65521U;
    }
    return (s2 << 16) | s1;
}

/* --- Self-contained RFC 1951 (Deflate) / RFC 1950 (Zlib) Inflater --- */

#define PUFF_MAXBITS   15
#define PUFF_MAXLCODES 286
#define PUFF_MAXDCODES 30
#define PUFF_MAXCODES  (PUFF_MAXLCODES + PUFF_MAXDCODES)
#define PUFF_FIXLCODES 288

struct puff_state {
    uint8_t *out;
    size_t outlen;
    size_t outcnt;
    const uint8_t *in;
    size_t inlen;
    size_t incnt;
    int bitbuf;
    int bitcnt;
};

struct puff_huff {
    short *count;
    short *symbol;
};

static int puff_bits(struct puff_state *s, int need, unsigned *val_out) {
    long val = s->bitbuf;
    while (s->bitcnt < need) {
        if (s->incnt == s->inlen) return 2;
        val |= (long)(s->in[s->incnt++]) << s->bitcnt;
        s->bitcnt += 8;
    }
    s->bitbuf = (int)(val >> need);
    s->bitcnt -= need;
    *val_out = (unsigned)(val & ((1L << need) - 1));
    return 0;
}

static int puff_stored(struct puff_state *s) {
    unsigned len, nlen;
    s->bitbuf = 0;
    s->bitcnt = 0;
    if (s->incnt + 4 > s->inlen) return 2;
    len  = (unsigned)s->in[s->incnt] | ((unsigned)s->in[s->incnt + 1] << 8);
    nlen = (unsigned)s->in[s->incnt + 2] | ((unsigned)s->in[s->incnt + 3] << 8);
    s->incnt += 4;
    if ((len ^ 0xFFFFU) != nlen) return -2;
    if (s->incnt + len > s->inlen) return 2;
    if (s->outcnt + len > s->outlen) return 1;
    memcpy(s->out + s->outcnt, s->in + s->incnt, len);
    s->incnt += len;
    s->outcnt += len;
    return 0;
}

static int puff_decode(struct puff_state *s, const struct puff_huff *h, int *sym_out) {
    int code = 0, first = 0, index = 0;
    int bitbuf = s->bitbuf;
    int left = s->bitcnt;
    const short *next = h->count + 1;
    int len;
    for (len = 1; len <= PUFF_MAXBITS; len++) {
        int count;
        if (left == 0) {
            if (s->incnt == s->inlen) return 2;
            bitbuf = s->in[s->incnt++];
            left = 8;
        }
        code |= bitbuf & 1;
        bitbuf >>= 1;
        left--;
        count = *next++;
        if (code - count < first) {
            s->bitbuf = bitbuf;
            s->bitcnt = left;
            *sym_out = h->symbol[index + (code - first)];
            return 0;
        }
        index += count;
        first += count;
        first <<= 1;
        code <<= 1;
    }
    return -10;
}

static int puff_construct(struct puff_huff *h, const short *length, int n) {
    short offs[PUFF_MAXBITS + 1];
    int len, sym, left;
    for (len = 0; len <= PUFF_MAXBITS; len++) h->count[len] = 0;
    for (sym = 0; sym < n; sym++) h->count[length[sym]]++;
    if (h->count[0] == n) return 0;

    left = 1;
    for (len = 1; len <= PUFF_MAXBITS; len++) {
        left <<= 1;
        left -= h->count[len];
        if (left < 0) return left;
    }

    offs[1] = 0;
    for (len = 1; len < PUFF_MAXBITS; len++) {
        offs[len + 1] = offs[len] + h->count[len];
    }
    for (sym = 0; sym < n; sym++) {
        if (length[sym] != 0) {
            h->symbol[offs[length[sym]]++] = (short)sym;
        }
    }
    return left;
}

static int puff_codes(struct puff_state *s,
                      const struct puff_huff *lencode,
                      const struct puff_huff *distcode) {
    static const short lens[29] = {
        3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31,
        35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258
    };
    static const short lext[29] = {
        0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2,
        3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0
    };
    static const short dists[30] = {
        1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193,
        257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145,
        8193, 12289, 16385, 24577
    };
    static const short dext[30] = {
        0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6,
        7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13
    };

    for (;;) {
        int sym = 0;
        int err = puff_decode(s, lencode, &sym);
        if (err != 0) return err;

        if (sym < 256) {
            if (s->outcnt == s->outlen) return 1;
            s->out[s->outcnt++] = (uint8_t)sym;
        } else if (sym > 256) {
            unsigned extra = 0;
            size_t len, dist;
            sym -= 257;
            if (sym >= 29) return -10;
            err = puff_bits(s, lext[sym], &extra);
            if (err != 0) return err;
            len = (size_t)lens[sym] + extra;

            err = puff_decode(s, distcode, &sym);
            if (err != 0) return err;
            err = puff_bits(s, dext[sym], &extra);
            if (err != 0) return err;
            dist = (size_t)dists[sym] + extra;

            if (dist > s->outcnt) return -11;
            if (s->outcnt + len > s->outlen) return 1;
            while (len--) {
                s->out[s->outcnt] = s->out[s->outcnt - dist];
                s->outcnt++;
            }
        } else {
            break;
        }
    }
    return 0;
}

static int puff_fixed(struct puff_state *s) {
    static int virgin = 1;
    static short lencnt[PUFF_MAXBITS + 1], lensym[PUFF_FIXLCODES];
    static short distcnt[PUFF_MAXBITS + 1], distsym[PUFF_MAXDCODES];
    static struct puff_huff lencode = {lencnt, lensym};
    static struct puff_huff distcode = {distcnt, distsym};

    if (virgin) {
        short lengths[PUFF_FIXLCODES];
        int sym = 0;
        for (; sym < 144; sym++) lengths[sym] = 8;
        for (; sym < 256; sym++) lengths[sym] = 9;
        for (; sym < 280; sym++) lengths[sym] = 7;
        for (; sym < PUFF_FIXLCODES; sym++) lengths[sym] = 8;
        puff_construct(&lencode, lengths, PUFF_FIXLCODES);

        for (sym = 0; sym < PUFF_MAXDCODES; sym++) lengths[sym] = 5;
        puff_construct(&distcode, lengths, PUFF_MAXDCODES);
        virgin = 0;
    }
    return puff_codes(s, &lencode, &distcode);
}

static int puff_dynamic(struct puff_state *s) {
    static const short order[19] = {
        16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15
    };
    unsigned v1 = 0, v2 = 0, v3 = 0;
    int nlen, ndist, ncode, idx, err;
    short lengths[PUFF_MAXCODES];
    short lencnt[PUFF_MAXBITS + 1], lensym[PUFF_MAXLCODES];
    short distcnt[PUFF_MAXBITS + 1], distsym[PUFF_MAXDCODES];
    struct puff_huff lencode;
    struct puff_huff distcode;

    lencode.count = lencnt;
    lencode.symbol = lensym;
    distcode.count = distcnt;
    distcode.symbol = distsym;

    if (puff_bits(s, 5, &v1) || puff_bits(s, 5, &v2) || puff_bits(s, 4, &v3)) return 2;

    nlen  = (int)v1 + 257;
    ndist = (int)v2 + 1;
    ncode = (int)v3 + 4;
    if (nlen > PUFF_MAXLCODES || ndist > PUFF_MAXDCODES) return -3;

    idx = 0;
    for (; idx < ncode; idx++) {
        unsigned cl = 0;
        if (puff_bits(s, 3, &cl)) return 2;
        lengths[order[idx]] = (short)cl;
    }
    for (; idx < 19; idx++) lengths[order[idx]] = 0;

    if (puff_construct(&lencode, lengths, 19) < 0) return -4;

    idx = 0;
    while (idx < nlen + ndist) {
        int sym = 0;
        err = puff_decode(s, &lencode, &sym);
        if (err != 0) return err;
        if (sym < 16) {
            lengths[idx++] = (short)sym;
        } else {
            short len = 0;
            unsigned rep = 0;
            if (sym == 16) {
                if (idx == 0) return -5;
                len = lengths[idx - 1];
                if (puff_bits(s, 2, &rep)) return 2;
                rep += 3;
            } else if (sym == 17) {
                if (puff_bits(s, 3, &rep)) return 2;
                rep += 3;
            } else {
                if (puff_bits(s, 7, &rep)) return 2;
                rep += 11;
            }
            if (idx + (int)rep > nlen + ndist) return -6;
            while (rep--) lengths[idx++] = len;
        }
    }

    if (lengths[256] == 0) return -9;

    err = puff_construct(&lencode, lengths, nlen);
    if (err < 0 || (err > 0 && nlen - lencode.count[0] != 1)) return -7;

    err = puff_construct(&distcode, lengths + nlen, ndist);
    if (err < 0 || (err > 0 && ndist - distcode.count[0] != 1)) return -8;

    return puff_codes(s, &lencode, &distcode);
}

static int zlib_inflate_exact(const uint8_t *zbuf, size_t zlen,
                              uint8_t *out, size_t expected_outlen) {
    uint8_t cmf, flg;
    struct puff_state s;
    unsigned last = 0;
    const uint8_t *tr;
    uint32_t expected_adler;

    if (zlen < 6) return -20;
    cmf = zbuf[0];
    flg = zbuf[1];
    if (((((unsigned)cmf << 8) | flg) % 31U) != 0) return -21;
    if ((cmf & 0x0FU) != 8U || ((cmf >> 4) > 7U)) return -22;
    if (flg & 0x20U) return -23;

    memset(&s, 0, sizeof(s));
    s.out = out;
    s.outlen = expected_outlen;
    s.in = zbuf + 2;
    s.inlen = zlen - 6;

    do {
        unsigned type = 0;
        int err;
        if (puff_bits(&s, 1, &last) || puff_bits(&s, 2, &type)) return 2;
        err = (type == 0) ? puff_stored(&s) :
              (type == 1) ? puff_fixed(&s)  :
              (type == 2) ? puff_dynamic(&s) : -1;
        if (err != 0) return err;
    } while (!last);

    if (s.incnt != s.inlen || s.outcnt != expected_outlen) return -24;

    tr = zbuf + zlen - 4;
    expected_adler = ((uint32_t)tr[0] << 24) |
                     ((uint32_t)tr[1] << 16) |
                     ((uint32_t)tr[2] << 8)  |
                     (uint32_t)tr[3];
    if (adler32_calc(out, expected_outlen) != expected_adler) return -25;

    return 0;
}

/* --- Terminal & Stream State --- */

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

static int write_all(int fd, const uint8_t *buf, size_t len, uint32_t *crc, size_t *total) {
    size_t off = 0;
    if (len == 0) return 0;
    *crc = update_crc32(*crc, buf, len);
    while (off < len) {
        ssize_t w = write(fd, buf + off, len - off);
        if (w < 0) {
            if (errno == EINTR) continue;
            return -1;
        }
        off += (size_t)w;
    }
    *total += len;
    return 0;
}

typedef struct {
    int out_fd;
    uint8_t outbuf[OUTBUF_SIZE];
    size_t out_pos;
    uint32_t crc;
    size_t total;

    uint8_t hdr[8];
    size_t hdr_len;
    int compressed;       /* -1 = probing, 0 = raw, 1 = B64Z zlib */
    uint32_t orig_size;

    uint8_t *comp_buf;
    size_t comp_len;
    size_t comp_cap;
} sink_state_t;

static int sink_flush_raw(sink_state_t *sk) {
    if (sk->out_pos == 0) return 0;
    if (write_all(sk->out_fd, sk->outbuf, sk->out_pos, &sk->crc, &sk->total) < 0) {
        perror("\nwrite");
        return -1;
    }
    sk->out_pos = 0;
    return 0;
}

static int sink_emit_raw_byte(sink_state_t *sk, uint8_t b) {
    if (sk->out_pos == OUTBUF_SIZE && sink_flush_raw(sk) < 0) return -1;
    sk->outbuf[sk->out_pos++] = b;
    return 0;
}

static int sink_emit_comp_byte(sink_state_t *sk, uint8_t b) {
    if (sk->comp_len == sk->comp_cap) {
        size_t new_cap = sk->comp_cap ? sk->comp_cap * 2 : (sk->orig_size ? sk->orig_size : 16384);
        uint8_t *nb;
        if (new_cap > MAX_INFLATE_SIZE) {
            fprintf(stderr, "\nERR: compressed stream exceeds max size\n");
            return -1;
        }
        nb = realloc(sk->comp_buf, new_cap);
        if (!nb) {
            perror("\nrealloc");
            return -1;
        }
        sk->comp_buf = nb;
        sk->comp_cap = new_cap;
    }
    sk->comp_buf[sk->comp_len++] = b;
    return 0;
}

static int sink_push_byte(sink_state_t *sk, uint8_t b) {
    size_t i;
    if (sk->compressed == 0) return sink_emit_raw_byte(sk, b);
    if (sk->compressed == 1) return sink_emit_comp_byte(sk, b);

    sk->hdr[sk->hdr_len++] = b;
    if (sk->hdr_len < 8) return 0;

    if (memcmp(sk->hdr, "B64Z", 4) == 0) {
        sk->orig_size = ((uint32_t)sk->hdr[4] << 24) |
                        ((uint32_t)sk->hdr[5] << 16) |
                        ((uint32_t)sk->hdr[6] << 8)  |
                        (uint32_t)sk->hdr[7];
        if (sk->orig_size > MAX_INFLATE_SIZE) {
            fprintf(stderr, "\nERR: invalid B64Z uncompressed size %u\n", sk->orig_size);
            return -1;
        }
        sk->compressed = 1;
        return 0;
    }

    sk->compressed = 0;
    for (i = 0; i < 8; i++) {
        if (sink_emit_raw_byte(sk, sk->hdr[i]) < 0) return -1;
    }
    return 0;
}

typedef struct {
    uint8_t q[4];
    int qlen;
    int pad_seen;
} dec_state_t;

static int push_b64_byte(dec_state_t *st, uint8_t c, sink_state_t *sk) {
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
        uint32_t w = ((uint32_t)st->q[0] << 18) |
                     ((uint32_t)st->q[1] << 12) |
                     ((uint32_t)st->q[2] << 6)  |
                     (uint32_t)st->q[3];
        if (sink_push_byte(sk, (uint8_t)(w >> 16)) < 0 ||
            sink_push_byte(sk, (uint8_t)(w >> 8))  < 0 ||
            sink_push_byte(sk, (uint8_t)w)         < 0) {
            return -1;
        }
        st->qlen = 0;
    }
    return 0;
}

int main(int argc, char **argv) {
    mode_t mode = 0644;
    int out_fd;
    sink_state_t sk;
    uint8_t inbuf[INBUF_SIZE];
    dec_state_t st;
    int eof_state = 0;
    int eof_seen = 0;
    int failed = 0;

    if (argc < 2) {
        fprintf(stderr, "Usage: %s <output_path> [mode_octal]\n", argv[0]);
        return 1;
    }

    if (argc >= 3) {
        char *endp = NULL;
        long parsed = strtol(argv[2], &endp, 8);
        if (!endp || *endp != '\0' || parsed < 0 || parsed > 07777) {
            fprintf(stderr, "ERR: invalid octal mode '%s'\n", argv[2]);
            return 1;
        }
        mode = (mode_t)parsed;
    }

    out_fd = open(argv[1], O_WRONLY | O_CREAT | O_TRUNC, mode);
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

    memset(&sk, 0, sizeof(sk));
    sk.out_fd = out_fd;
    sk.crc = 0xFFFFFFFFU;
    sk.compressed = -1;
    memset(&st, 0, sizeof(st));

    if (tty_modified) {
        printf("READY: send base64, end with EOF on its own line\n");
        fflush(stdout);
    }

    while (!eof_seen && !failed) {
        ssize_t i;
        ssize_t r = read(STDIN_FILENO, inbuf, sizeof(inbuf));
        if (r < 0) {
            if (errno == EINTR) continue;
            perror("\nread");
            failed = 1;
            break;
        }
        if (r == 0) break;

        for (i = 0; i < r; i++) {
            uint8_t c = inbuf[i];

            if (eof_state >= 0) {
                static const uint8_t prefix[3] = {'E', 'O', 'F'};
                int p;
                if (eof_state == 0 && c == 'E') { eof_state = 1; continue; }
                if (eof_state == 1 && c == 'O') { eof_state = 2; continue; }
                if (eof_state == 2 && c == 'F') { eof_state = 3; continue; }
                if (eof_state == 3 && (c == '\n' || c == '\r' || c == ' ' || c == '\t')) {
                    eof_seen = 1;
                    break;
                }
                for (p = 0; p < eof_state; p++) {
                    if (push_b64_byte(&st, prefix[p], &sk) < 0) {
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

            if (push_b64_byte(&st, c, &sk) < 0) {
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
                uint32_t w = ((uint32_t)st.q[0] << 18) | ((uint32_t)st.q[1] << 12) | ((uint32_t)st.q[2] << 6);
                if (sink_push_byte(&sk, (uint8_t)(w >> 16)) < 0 ||
                    sink_push_byte(&sk, (uint8_t)(w >> 8))  < 0) {
                    failed = 1;
                }
            }
        } else if (st.pad_seen == 2) {
            if (st.qlen != 2 || (st.q[1] & 0x0FU) != 0) {
                fprintf(stderr, "\nERR: corrupted double-'=' final group\n");
                failed = 1;
            } else {
                uint32_t w = ((uint32_t)st.q[0] << 18) | ((uint32_t)st.q[1] << 12);
                if (sink_push_byte(&sk, (uint8_t)(w >> 16)) < 0) {
                    failed = 1;
                }
            }
        }
    }

    if (!failed) {
        if (sk.compressed == 1) {
            uint8_t *inflated = malloc(sk.orig_size ? sk.orig_size : 1);
            if (!inflated) {
                perror("\nmalloc");
                failed = 1;
            } else {
                int zerr = zlib_inflate_exact(sk.comp_buf, sk.comp_len, inflated, sk.orig_size);
                if (zerr != 0) {
                    fprintf(stderr, "\nERR: zlib inflate failed (code=%d)\n", zerr);
                    failed = 1;
                } else if (write_all(sk.out_fd, inflated, sk.orig_size, &sk.crc, &sk.total) < 0) {
                    perror("\nwrite");
                    failed = 1;
                }
                free(inflated);
            }
        } else {
            if (sk.compressed == -1) {
                size_t i;
                for (i = 0; i < sk.hdr_len; i++) {
                    if (sink_emit_raw_byte(&sk, sk.hdr[i]) < 0) {
                        failed = 1;
                        break;
                    }
                }
            }
            if (!failed && sink_flush_raw(&sk) < 0) {
                failed = 1;
            }
        }
    }

    free(sk.comp_buf);

    if (!failed && argc >= 3 && fchmod(out_fd, mode) < 0 && errno != ENOSYS) {
        perror("\nfchmod");
        failed = 1;
    }
    if (!failed && fsync(out_fd) < 0 && errno != ENOSYS) {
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

    if (sk.compressed == 1) {
        printf("OK: %lu bytes -> %s (crc32=0x%08x, zlib %luB)\n",
               (unsigned long)sk.total, argv[1], sk.crc ^ 0xFFFFFFFFU, (unsigned long)sk.comp_len);
    } else {
        printf("OK: %lu bytes -> %s (crc32=0x%08x)\n",
               (unsigned long)sk.total, argv[1], sk.crc ^ 0xFFFFFFFFU);
    }
    return 0;
}
