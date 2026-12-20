/* shm_dump: read the ACUA shared-memory tables and decode them.
 *
 * usage: shm_dump [name]
 *   default name is TTBL
 *
 * TTBL is 8192 bytes of 0x10-byte thread records:
 *   { ushort id; uint pid; uint tid; uint extra; }
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <errno.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/stat.h>

int main(int argc, char **argv)
{
    const char *name = argc > 1 ? argv[1] : "TTBL";
    char path[128];
    int fd, i, n;
    struct stat st;
    unsigned char *p;

    setvbuf(stdout, NULL, _IOLBF, 0);
    snprintf(path, sizeof(path), "/tmp/SHM/%s", name);

    fd = shm_open(path, O_RDWR, 0777);
    if (fd < 0) {
        printf("shm_open(%s) failed errno=%d (%s)\n", path, errno,
               strerror(errno));
        return 1;
    }
    if (fstat(fd, &st) != 0) {
        printf("fstat failed errno=%d\n", errno);
        return 1;
    }
    printf("%s size=%ld\n", path, (long)st.st_size);
    if (st.st_size <= 0)
        return 0;

    p = mmap(0, st.st_size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (p == MAP_FAILED) {
        printf("mmap failed errno=%d\n", errno);
        return 1;
    }

    if (strcmp(name, "TTBL") == 0) {
        n = st.st_size / 0x10;
        for (i = 0; i < n; i++) {
            unsigned char *r = p + i * 0x10;
            unsigned short id;
            unsigned pid, tid, extra;
            memcpy(&id, r, 2);
            memcpy(&pid, r + 4, 4);
            memcpy(&tid, r + 8, 4);
            memcpy(&extra, r + 12, 4);
            if (id || pid || tid || extra)
                printf("  [%3d] id=0x%04x pid=%u tid=%u extra=0x%x\n",
                       i, id, pid, tid, extra);
        }
    } else {
        for (i = 0; i < st.st_size && i < 512; i += 16) {
            int j;
            printf("  %04x:", i);
            for (j = 0; j < 16 && i + j < st.st_size; j++)
                printf(" %02x", p[i + j]);
            printf("\n");
        }
    }

    munmap(p, st.st_size);
    close(fd);
    return 0;
}