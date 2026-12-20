/* memread: read another process's address space on QNX 6.5.
 *
 * usage: memread <pid> <vaddr> <len> [hexpattern]
 *
 * Opens /proc/<pid>/as, seeks to <vaddr>, reads <len> bytes and prints a
 * hexdump.  With a 5th argument (hex bytes, e.g. 6b65795f6d61696e for
 * "key_main") it scans the range in 64 KB chunks and prints every match
 * offset instead of dumping.
 *
 * Strictly read-only: the file is opened O_RDONLY and never written.
 * No ptrace, no signals, no ioctl.
 */
#include <stdio.h>
#include <stdlib.h>
#include <fcntl.h>
#include <unistd.h>
#include <string.h>
#include <sys/types.h>

#define CHUNK 65536

static int hexval(int c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

int main(int argc, char **argv)
{
    char path[64];
    unsigned char buf[4096];
    unsigned char *pat = NULL;
    int patlen = 0;
    unsigned long pid, addr, len;
    int fd, n, i, j;

    if (argc < 4) {
        printf("usage: %s <pid> <vaddr> <len> [hexpattern]\n", argv[0]);
        return 1;
    }
    pid  = strtoul(argv[1], 0, 0);
    addr = strtoul(argv[2], 0, 0);
    len  = strtoul(argv[3], 0, 0);
    if (len == 0)
        return 0;

    if (argc >= 5) {
        const char *h = argv[4];
        int hl = (int)strlen(h);
        if (hl < 2 || (hl & 1)) {
            printf("bad hex pattern\n");
            return 1;
        }
        patlen = hl / 2;
        pat = (unsigned char *)malloc((size_t)patlen);
        if (!pat) return 1;
        for (i = 0; i < patlen; i++) {
            int hi = hexval(h[i * 2]), lo = hexval(h[i * 2 + 1]);
            if (hi < 0 || lo < 0) { printf("bad hex pattern\n"); return 1; }
            pat[i] = (unsigned char)((hi << 4) | lo);
        }
    }

    snprintf(path, sizeof(path), "/proc/%lu/as", pid);
    fd = open(path, O_RDONLY);
    if (fd < 0) {
        perror(path);
        return 2;
    }

    if (!pat) {
        if (len > sizeof(buf))
            len = sizeof(buf);
        if (lseek(fd, (off_t)addr, SEEK_SET) == (off_t)-1) {
            perror("lseek");
            close(fd);
            return 3;
        }
        n = read(fd, buf, (size_t)len);
        if (n < 0) {
            perror("read");
            close(fd);
            return 4;
        }
        printf("%s @ 0x%08lx: %d/%lu bytes\n", path, addr, n, len);
        for (i = 0; i < n; i += 16) {
            printf("  %08lx:", addr + (unsigned long)i);
            for (j = 0; j < 16; j++) {
                if (i + j < n) printf(" %02x", buf[i + j]);
                else printf("   ");
            }
            printf("  |");
            for (j = 0; j < 16 && i + j < n; j++) {
                unsigned char c = buf[i + j];
                putchar((c >= 0x20 && c < 0x7f) ? c : '.');
            }
            printf("|\n");
        }
        close(fd);
        return 0;
    }

    /* scan mode */
    {
        unsigned char *cb = (unsigned char *)malloc(CHUNK + (size_t)patlen);
        unsigned long off, end = addr + len;
        int found = 0;
        if (!cb) { close(fd); return 1; }
        for (off = addr; off < end; off += CHUNK) {
            unsigned long want = end - off;
            int got;
            if (want > CHUNK) want = CHUNK;
            if (lseek(fd, (off_t)off, SEEK_SET) == (off_t)-1)
                break;
            got = read(fd, cb, (size_t)want);
            if (got <= 0)
                continue;
            for (i = 0; i + patlen <= got; i++) {
                if (memcmp(cb + i, pat, (size_t)patlen) == 0) {
                    printf("match @ 0x%08lx\n", off + (unsigned long)i);
                    found++;
                }
            }
        }
        printf("scan 0x%08lx..0x%08lx: %d matches\n", addr, end, found);
        free(cb);
    }
    close(fd);
    return 0;
}