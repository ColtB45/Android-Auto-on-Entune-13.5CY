/* key_probe: dump every ACUA key/remote-controller message.
 *
 * Discovery tool.  Registers on group 0x80000041 (Sw_Manager key) and
 * optionally 0x80000042 (remote controller), then prints the command,
 * length, source pno and payload of everything that arrives.  Press one
 * physical button at a time to learn the mapping.  This is how the nine
 * buttons in touch_diag.c were identified.
 *
 * usage: key_probe [seconds] [pno] [options]
 *
 *   seconds        run time, default 60
 *   pno            ACUA node, default 0x7f02
 *   --rc           also register group 0x80000042 (remote controller)
 *   --touch        also register group 0x80000040 (touch), for comparison
 *   --nokey        skip group 0x80000041
 *   --norecv       register only, do not receive
 *   --interval <ms>  listener interval for the touch entry
 *   --res <h> <v>    listener resolution for the touch entry
 *   --dump         print vehicle.exe's listener table and exit
 *   --purge <pno>  remove that pno's group-0x80000040 entries and exit
 *
 * Registration appends to vehicle.exe's table, so this does not take
 * anything away from the stock UI.  Touch and remote-controller entries
 * are unregistered again on exit; a key entry cannot be, because
 * vehicle.exe's op-2 handler only matches group 0x80000040.  The tool
 * therefore checks the live table first and reuses an existing
 * (pno, 0x80000041) entry instead of appending a duplicate.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <setjmp.h>
#include <ucontext.h>
#include <unistd.h>
#include <pthread.h>
#include <dlfcn.h>
#include <time.h>
#include <errno.h>
#include <fcntl.h>
#include <dirent.h>

#include "acua_gotfix.h"

#define OFF_GETPNO  0x6a584u
#define GRP_TOUCH   0x80000040u
#define GRP_KEY     0x80000041u
#define GRP_RC      0x80000042u
#define RCV_SIZE    0x410
#define DEFAULT_PNO 0x7f02

typedef int  (*fn_setup)(void);
typedef unsigned short (*fn_getpno)(void);
typedef int  (*fn_setinfo)(unsigned short, unsigned, unsigned, unsigned);
typedef int  (*fn_regkey)(unsigned short);
typedef int  (*fn_delivery)(unsigned short, unsigned, unsigned char,
                            unsigned char, unsigned short, unsigned short,
                            unsigned short);
typedef int  (*fn_rcv)(unsigned short, unsigned short, void *, int);
typedef int  (*fn_regnode)(unsigned, int, int);

static void hexdump(const unsigned char *p, int n);

#define MAX_CODES 64

static unsigned char seen[MAX_CODES][12];
static int seen_n[MAX_CODES];
static int seen_count;

static void record_code(const unsigned char *pl, int n)
{
    int i, k;

    if (n > 12) n = 12;
    for (i = 0; i < seen_count; i++)
        if (seen_n[i] == n && !memcmp(seen[i], pl, (size_t)n)) return;
    if (seen_count >= MAX_CODES) return;
    memcpy(seen[seen_count], pl, (size_t)n);
    seen_n[seen_count] = n;
    seen_count++;
}

static void dump_codes(void)
{
    int i, k;

    printf("--- %d distinct payloads ---\n", seen_count);
    for (i = 0; i < seen_count; i++) {
        printf("  code %2d: ", i);
        hexdump(seen[i], seen_n[i]);
        printf("\n");
    }
}

static sigjmp_buf jb;
static volatile sig_atomic_t stop_flag;
static volatile sig_atomic_t fault_flag;

static void on_stop(int sig)
{
    (void)sig;
    stop_flag = 1;
}

static void on_fault(int sig, siginfo_t *si, void *ucv)
{
    ucontext_t *uc = (ucontext_t *)ucv;
    fault_flag = 1;
    printf("FAULT sig=%d addr=%p pc=%p lr=%p\n", sig,
           si ? si->si_addr : 0,
           uc ? (void *)uc->uc_mcontext.cpu.gpr[15] : 0,
           uc ? (void *)uc->uc_mcontext.cpu.gpr[14] : 0);
    siglongjmp(jb, 1);
}

static long ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000L + ts.tv_nsec / 1000000L;
}

static void hexdump(const unsigned char *p, int n)
{
    int i;
    for (i = 0; i < n; i++) printf("%02X ", p[i]);
}


/* ---- vehicle.exe listener table inspection ------------------------- */

#define REG_COUNT   0x14a7a4u
#define REG_BASE    0x14a7a8u
#define REG_STRIDE  0x18
#define REG_MAX     30

typedef struct {
    unsigned       group;
    unsigned short pno, interval, hres, vres;
    unsigned char  flag, op, dispatch;
} reg_ent;

static int as_read(int fd, unsigned addr, void *buf, int len)
{
    unsigned char *p = (unsigned char *)buf;
    int got = 0;
    if (lseek(fd, (off_t)addr, SEEK_SET) == (off_t)-1) return -1;
    while (got < len) {
        int n = (int)read(fd, p + got, (size_t)(len - got));
        if (n <= 0) return -1;
        got += n;
    }
    return 0;
}

static int read_regs(int pid, reg_ent *out, int max)
{
    unsigned char b[REG_MAX * REG_STRIDE];
    unsigned char c[4];
    unsigned cnt;
    char path[64];
    int fd, i, n;

    snprintf(path, sizeof(path), "/proc/%d/as", pid);
    fd = open(path, O_RDONLY);
    if (fd < 0) return -1;
    if (as_read(fd, REG_COUNT, c, 4) != 0) { close(fd); return -1; }
    memcpy(&cnt, c, 4);
    if (cnt > REG_MAX) cnt = REG_MAX;
    if (cnt > (unsigned)max) cnt = (unsigned)max;
    n = (int)cnt * REG_STRIDE;
    if (n && as_read(fd, REG_BASE, b, n) != 0) { close(fd); return -1; }
    close(fd);

    for (i = 0; i < (int)cnt; i++) {
        const unsigned char *p = b + i * REG_STRIDE;
        memcpy(&out[i].group, p, 4);
        memcpy(&out[i].pno, p + 4, 2);
        out[i].flag     = p[6];
        out[i].op       = p[7];
        memcpy(&out[i].interval, p + 8, 2);
        memcpy(&out[i].hres, p + 10, 2);
        memcpy(&out[i].vres, p + 12, 2);
        out[i].dispatch = p[0x10];
    }
    return (int)cnt;
}

static int find_vehicle_pid(void)
{
    FILE *f;
    char line[256];
    int pid = 0;

    f = popen("pidin ar 2>/dev/null", "r");
    if (f) {
        while (fgets(line, sizeof(line), f))
            if (strstr(line, "vehicle.exe")) { pid = atoi(line); break; }
        pclose(f);
    }
    return pid;
}

static int table_has(unsigned short pno, unsigned group)
{
    reg_ent e[REG_MAX];
    int pid = find_vehicle_pid();
    int n, i;

    if (pid <= 0) return 0;
    n = read_regs(pid, e, REG_MAX);
    for (i = 0; i < n; i++)
        if (e[i].pno == pno && e[i].group == group) return 1;
    return 0;
}

static void dump_regs(void)
{
    reg_ent e[REG_MAX];
    int pid = find_vehicle_pid();
    int n, i;

    if (pid <= 0) { printf("dump: vehicle.exe not found\n"); return; }
    n = read_regs(pid, e, REG_MAX);
    if (n < 0) { printf("dump: cannot read table of pid %d\n", pid); return; }
    printf("dump: vehicle.exe pid %d, %d entries\n", pid, n);
    for (i = 0; i < n; i++)
        printf("  %2d grp=0x%08x pno=0x%04x flag=%u op=%u int=%u %ux%u"
               " disp=%u\n", i, e[i].group, e[i].pno, e[i].flag, e[i].op,
               e[i].interval, e[i].hres, e[i].vres, e[i].dispatch);
}

int main(int argc, char **argv)
{
    struct sigaction sa;
    fn_setup setup; fn_getpno getpno; fn_setinfo setinfo;
    fn_regkey regkey; fn_delivery delivery; fn_rcv rcv;
    fn_regnode regnode;
    void *H;
    unsigned base;
    unsigned short want = DEFAULT_PNO, pno;
    unsigned char buf[RCV_SIZE];
    int secs = 60, i, r, k, rc;
    int use_rc = 0, use_touch = 0, nreg = 0, norecv = 0, nokey = 0;
    int interval = 0, hres = 0, vres = 0, dump = 0, purge = 0;
    unsigned short target = 0;
    long t0;

    setvbuf(stdout, NULL, _IOLBF, 0);

    {
        int pos = 0;
        for (i = 1; i < argc; i++) {
            if (!strcmp(argv[i], "--rc")) { use_rc = 1; continue; }
            if (!strcmp(argv[i], "--touch")) { use_touch = 1; continue; }
            if (!strcmp(argv[i], "--norecv")) { norecv = 1; continue; }
            if (!strcmp(argv[i], "--nokey")) { nokey = 1; continue; }
            if (!strcmp(argv[i], "--dump")) { dump = 1; continue; }
            if (!strcmp(argv[i], "--purge")) {
                purge = 1;
                if (i + 1 < argc) target = (unsigned short)strtoul(argv[++i], 0, 0);
                continue;
            }
            if (!strcmp(argv[i], "--interval") && i + 1 < argc) {
                interval = atoi(argv[++i]);
                continue;
            }
            if (!strcmp(argv[i], "--res") && i + 2 < argc) {
                hres = atoi(argv[++i]);
                vres = atoi(argv[++i]);
                continue;
            }
            if (argv[i][0] == '-') {
                printf("bad option %s\n", argv[i]);
                return 1;
            }
            if (pos == 0) { secs = atoi(argv[i]); pos++; }
            else if (pos == 1) {
                want = (unsigned short)strtoul(argv[i], 0, 0);
                pos++;
            }
        }
    }

    if (dump) { dump_regs(); return 0; }

    /* Unregistering a non-touch group only matches the caller's own pno,
     * so a purge has to run as the pno being purged.  It never receives. */
    if (purge && target != 0) want = target;

    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_stop;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    sa.sa_handler = on_fault;
    sa.sa_flags = SA_SIGINFO;
    sigaction(SIGSEGV, &sa, NULL);
    sigaction(SIGBUS, &sa, NULL);
    sigaction(SIGABRT, &sa, NULL);

    if (!dlopen("/fs/sd0/libcpp.so.4", RTLD_NOW | RTLD_GLOBAL))
        printf("libcpp preload failed: %s\n", dlerror());
    H = dlopen("/fs/sd0/libacua.so", RTLD_NOW | RTLD_GLOBAL);
    if (!H) { printf("dlopen failed: %s\n", dlerror()); return 1; }

    base = (unsigned)dlsym(H, "_sys_GetPno") - OFF_GETPNO;
    acua_gotfix_apply(H, base);

    setup   = (fn_setup)dlsym(H, "_sys_SetupMM21API");
    getpno  = (fn_getpno)dlsym(H, "_sys_GetPno");
    setinfo = (fn_setinfo)dlsym(H, "_sys_SetThreadInfo");
    regkey  = (fn_regkey)dlsym(H, "Sw_Manager_registerListener_Key");
    delivery= (fn_delivery)dlsym(H, "_Z24Sw_Manager_DeliveryEntrytjhhttt");
    rcv     = (fn_rcv)dlsym(H, "_sys_RcvMsg");
    regnode = (fn_regnode)dlsym(H, "ArtMsg_RegisterNode_mm21");

    if (!setup || !getpno || !setinfo || !regkey || !delivery || !rcv) {
        printf("missing symbols\n");
        return 2;
    }

    if (sigsetjmp(jb, 1)) { printf("fault during bootstrap\n"); return 3; }
    printf("setup: %d\n", setup());
    printf("setinfo: %d\n", setinfo(want, (unsigned)getpid(),
                                   (unsigned)pthread_self(), 0));
    pno = getpno();
    printf("pno=0x%04x (requested 0x%04x)\n", pno, want);
    if (pno != want) { printf("STOP: pno not accepted\n"); return 3; }

    if (regnode) {
        rc = regnode(pno, (int)getpid(), (int)pthread_self());
        printf("ArtMsg_RegisterNode_mm21 -> %d\n", rc);
    }

    if (purge) {
        static const unsigned groups[3] = { GRP_TOUCH, GRP_KEY, GRP_RC };
        int gi;
        if (target == 0) { printf("purge: no pno given\n"); return 1; }
        printf("purge: pno 0x%04x\n", target);
        for (gi = 0; gi < 3; gi++) {
            int removed = 0;
            for (i = 0; i < 64; i++) {
                if (sigsetjmp(jb, 1)) { printf("purge: fault\n"); break; }
                rc = delivery(target, groups[gi], 2, 1, 0, 0, 0);
                if ((unsigned)rc == 0xfffffffc) break;
                if (rc == 0) { removed++; continue; }
                printf("purge: group 0x%08x -> 0x%08x\n",
                       groups[gi], (unsigned)rc);
                break;
            }
            printf("purge: group 0x%08x removed %d\n", groups[gi], removed);
        }
        dump_regs();
        return 0;
    }

    if (!nokey) {
        if (sigsetjmp(jb, 1)) { printf("fault during register\n"); return 4; }
        if (table_has(pno, GRP_KEY)) {
            printf("key 0x%04x already registered; reusing\n", pno);
            nreg = 0;
            goto keys_done;
        }
        if (interval || hres || vres) {
            rc = delivery(pno, GRP_KEY, 1, 1, (unsigned short)interval,
                          (unsigned short)hres, (unsigned short)vres);
            printf("DeliveryEntry(key 0x%04x, int=%d, %dx%d) -> %d\n",
                   pno, interval, hres, vres, rc);
        } else {
            rc = regkey(pno);
            printf("registerListener_Key(0x%04x) -> %d\n", pno, rc);
        }
        if (rc != 0) { printf("STOP: key register failed\n"); return 5; }
        nreg = 1;
    }
keys_done:

    if (use_rc) {
        rc = delivery(pno, GRP_RC, 1, 1, 0, 0, 0);
        printf("DeliveryEntry(0x%04x, 0x%08x, 1) -> %d\n", pno, GRP_RC, rc);
        if (rc == 0) nreg |= 2;
    }
    if (use_touch) {
        rc = delivery(pno, GRP_TOUCH, 1, 1, 0, 0, 0);
        printf("DeliveryEntry(0x%04x, 0x%08x, 1) -> %d\n", pno, GRP_TOUCH, rc);
        if (rc == 0) nreg |= 4;
    }

    /* The ACUA queue outlives the process, so drop anything left over
     * from an earlier run before the timed window starts. */
    if (!norecv) {
        int drained = 0;
        for (k = 0; k < 256; k++) {
            if (sigsetjmp(jb, 1)) { printf("fault while draining\n"); break; }
            if (rcv(pno, RCV_SIZE, buf, 1) != 1) break;
            drained++;
        }
        if (drained) printf("drained %d stale message(s)\n", drained);
    }

    printf("listening for %d s; press one button at a time\n", secs);
    t0 = ms();

    while (!stop_flag && ms() - t0 < (long)secs * 1000L) {
        if (sigsetjmp(jb, 1)) { fault_flag = 1; break; }
        if (norecv) { usleep(50000); continue; }
        for (k = 0; k < 64; k++) {
            r = rcv(pno, RCV_SIZE, buf, 1);
            if (r != 1) break;
            {
                unsigned short src = *(unsigned short *)(buf + 0x04);
                unsigned short cmd = *(unsigned short *)(buf + 0x08);
                unsigned short len = *(unsigned short *)(buf + 0x0a);
                int n = len < 32 ? len : 32;
                unsigned char *pl = (unsigned char *)(buf + 0x10);
                unsigned long long mask = 0;
                int bi, j;

                for (j = 0; j < 8 && j < n - 4; j++)
                    mask |= (unsigned long long)pl[4 + j] << (8 * j);

                printf("[%5ld ms] src=0x%04x cmd=0x%04x len=%3u  ",
                       ms() - t0, src, cmd, len);
                hexdump(pl, n);
                if (mask) {
                    printf("   bits:");
                    for (bi = 0; bi < 64; bi++)
                        if (mask & (1ULL << bi)) printf(" %d", bi);
                }
                printf("\n");
                record_code(pl, n);
            }
        }
        if (fault_flag) { printf("fault in receive loop\n"); break; }
        usleep(5000);
    }

    if (fault_flag) printf("faulted\n");
    else if (stop_flag) printf("signal received\n");
    else printf("timeout reached\n");

    if (nreg) {
        if (sigsetjmp(jb, 1)) {
            printf("fault during unregister\n");
        } else {
            if (nreg & 1) {
                rc = delivery(pno, GRP_KEY, 2, 1, 0, 0, 0);
                printf("unregister key 0x%04x -> %d\n", pno, rc);
            }
            if (nreg & 2) {
                rc = delivery(pno, GRP_RC, 2, 1, 0, 0, 0);
                printf("unregister rc 0x%04x -> %d\n", pno, rc);
            }
            if (nreg & 4) {
                rc = delivery(pno, GRP_TOUCH, 2, 1, 0, 0, 0);
                printf("unregister touch 0x%04x -> %d\n", pno, rc);
            }
        }
    }
    dump_codes();
    printf("done\n");
    return 0;
}