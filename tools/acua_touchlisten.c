/* acua_touchlisten: one-shot ACUA 0x210 panel touch listener.
 *
 * usage: acua_touchlisten [seconds] [pno]
 *
 *   seconds  bounded run time, default 30
 *   pno      ACUA node number to install in TTBL, default 0x7f01
 *
 * Shape (TOUCH_HANDOFF.md §6.2 + §7):
 *
 *   1. bootstrap exactly like acua_probe16.c:
 *        dlopen libcpp.so.4 (RTLD_NOW|RTLD_GLOBAL)
 *        dlopen libacua.so
 *        base = dlsym(_sys_GetPno) - 0x6a584
 *        acua_gotfix_apply(H, base)
 *        _sys_SetupMM21API()
 *        _sys_SetThreadInfo(pno, getpid(), pthread_self(), 0)
 *        pno = _sys_GetPno()
 *
 *   2. unregister-first recovery: drain stale entries left behind by the
 *      old polling probes for every pno they used (0x7f01 and 0x0000)
 *      before asking for a reboot.  Sw_Manager_unregisterListener_Touch()
 *      returns void (verified in Ghidra at 0x5f144), so the drain calls
 *      Sw_Manager_DeliveryEntry(pno, 0x80000040, op=2, flag=1, 0,0,0)
 *      directly -- byte-for-byte what unregister does -- because only that
 *      path returns the server verdict we need to stop on (-4 = empty).
 *
 *   3. register ONCE: Sw_Manager_registerListener_Touch(pno, 100, 800, 480).
 *      A -5 reply means vehicle.exe's 30-entry table is still full; report
 *      and stop.  Never loop the registration and never restart vehicle.exe.
 *
 *   4. receive on the SAME thread that was passed to _sys_SetThreadInfo,
 *      non-blocking (_sys_RcvMsg(pno, size, buf, 1)) with a short sleep, for
 *      at most `seconds`.  Every 0x210 message dumps the 0x10-byte header
 *      plus the full 0x10-byte payload (buffer +0x00..+0x1f).
 *
 *   5. SIGINT/SIGTERM and the timeout both fall through to a clean
 *      unregister before exit.  vehicle.exe is never signalled.
 *
 * Hard rules honoured: no /dev/i2c4, no libscreen, no kingdom.exe restart,
 * no writes to /fs/sd0.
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

#include "acua_gotfix.h"

#define OFF_GETPNO  0x6a584u   /* _sys_GetPno st_value (file offset) */

#define CMD_TOUCH   0x80000040u /* touch subscription cmd */
#define MSG_TOUCH   0x210       /* decoded point message id  */
#define RCV_SIZE    0x410       /* receive buffer size       */
#define DEFAULT_PNO 0x7f01
#define DRAIN_MAX   40          /* per-pno drain iterations  */
#define POLL_US     10000       /* 10 ms between non-blocking polls */

/* pnos the old probes registered with: probe16/17/touchlisten used 0x7f01,
 * probe/probe4/probe5/probe6/probe10/probe14 used _sys_GetPno() with no
 * TTBL entry, i.e. 0. */
static const unsigned short old_pnos[] = { 0x7f01, 0x0000 };
#define N_OLD (sizeof(old_pnos) / sizeof(old_pnos[0]))

typedef int  (*fn_setup)(void);
typedef unsigned short (*fn_getpno)(void);
typedef int  (*fn_setinfo)(unsigned short, unsigned, unsigned, unsigned);
typedef int  (*fn_reg)(unsigned short, unsigned, unsigned short,
                       unsigned short);
typedef void (*fn_unreg)(unsigned short);
typedef int  (*fn_delivery)(unsigned short, unsigned, unsigned char,
                            unsigned char, unsigned short, unsigned short,
                            unsigned short);
typedef int  (*fn_rcv)(unsigned short, unsigned short, void *, int);
typedef int  (*fn_sndmsg)(unsigned short, unsigned short, unsigned short,
                          unsigned short, const void *);
/* ArtMsg node registration: without this the pno is unknown to the ArtMsg
 * node manager and every _sys_SndMsg/_sys_RcvMsg to it returns -3. */
typedef int  (*fn_regnode)(unsigned, int, int);

static void *H;
static unsigned base;
static sigjmp_buf jb;
static volatile sig_atomic_t stop_flag;

static void on_stop(int sig)
{
    (void)sig;
    stop_flag = 1;
}

static void segv(int sig, siginfo_t *si, void *ucv)
{
    ucontext_t *uc = (ucontext_t *)ucv;
    unsigned *g = uc->uc_mcontext.cpu.gpr;
    (void)sig;
    printf("  !! SIGSEGV addr=%p pc=0x%08x lr=0x%08x\n",
           si ? si->si_addr : (void *)0, g[15], g[14]);
    if (g[15] >= base && g[15] < base + 0xcc000)
        printf("     pc is libacua+0x%06x\n", g[15] - base);
    siglongjmp(jb, 1);
}

static long ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000L + ts.tv_nsec / 1000000L;
}

static void hexdump(const char *tag, const unsigned char *p, int n)
{
    int i;
    printf("           %s:", tag);
    for (i = 0; i < n; i++)
        printf(" %02x", p[i]);
    printf("\n");
}

int main(int argc, char **argv)
{
    struct sigaction sa, st;
    fn_setup    setup;
    fn_getpno   getpno;
    fn_setinfo  setinfo;
    fn_reg      reg;
    fn_unreg    unreg;
    fn_delivery delivery;
    fn_rcv      rcv;
    fn_sndmsg   sndmsg;
    fn_regnode  regnode;

    unsigned short want;
    unsigned short pno;
    unsigned char buf[RCV_SIZE];
    unsigned short cmd, len;
    const unsigned char *p;
    unsigned char state, press;
    unsigned short ax, ay, bx, by;

    int secs, rc, r, i, k, it;
    int removed, registered = 0, nmsg = 0, nbad = 0;
    long t0, now;
    /* receive return-code histogram: index r+4 for r in -4..4 */
    int rc_hist[9];
    int rc_other = 0, rc_first_other = 0;
    int selfsend = 0;

    setvbuf(stdout, NULL, _IOLBF, 0);

    secs = argc > 1 ? atoi(argv[1]) : 30;
    if (secs < 1)    secs = 1;
    if (secs > 3600) secs = 3600;
    want = argc > 2 ? (unsigned short)strtoul(argv[2], 0, 0) : DEFAULT_PNO;
    selfsend = argc > 3 && strcmp(argv[3], "self") == 0;

    printf("acua_touchlisten: %d s, pno 0x%04x\n", secs, want);

    /* SIGINT/SIGTERM -> clean unregister before exit. */
    memset(&st, 0, sizeof(st));
    st.sa_handler = on_stop;
    sigemptyset(&st.sa_mask);
    sigaction(SIGINT, &st, NULL);
    sigaction(SIGTERM, &st, NULL);

    /* Fault trap: libacua is dlopen()ed and partially understood. */
    memset(&sa, 0, sizeof(sa));
    sa.sa_sigaction = segv;
    sa.sa_flags = SA_SIGINFO;
    sigaction(SIGSEGV, &sa, NULL);
    sigaction(SIGBUS, &sa, NULL);

    /* ---- bootstrap (same as acua_probe16.c) ---- */
    if (!dlopen("/fs/sd0/libcpp.so.4", RTLD_NOW | RTLD_GLOBAL))
        printf("libcpp preload failed: %s\n", dlerror());
    H = dlopen("/fs/sd0/libacua.so", RTLD_NOW | RTLD_GLOBAL);
    if (!H) { printf("dlopen failed: %s\n", dlerror()); return 1; }

    base = (unsigned)dlsym(H, "_sys_GetPno") - OFF_GETPNO;
    acua_gotfix_apply(H, base);

    setup    = (fn_setup)dlsym(H, "_sys_SetupMM21API");
    getpno   = (fn_getpno)dlsym(H, "_sys_GetPno");
    setinfo  = (fn_setinfo)dlsym(H, "_sys_SetThreadInfo");
    reg      = (fn_reg)dlsym(H, "Sw_Manager_registerListener_Touch");
    unreg    = (fn_unreg)dlsym(H, "Sw_Manager_unregisterListener_Touch");
    delivery = (fn_delivery)dlsym(H, "_Z24Sw_Manager_DeliveryEntrytjhhttt");
    rcv      = (fn_rcv)dlsym(H, "_sys_RcvMsg");
    sndmsg   = (fn_sndmsg)dlsym(H, "_Z17Sw_Manager_SndMsgttttPKv");
    regnode  = (fn_regnode)dlsym(H, "ArtMsg_RegisterNode_mm21");
    printf("diag: base=0x%08x rcv=0x%08x sndmsg=0x%08x\n",
           base, (unsigned)rcv, (unsigned)sndmsg);
    if (base && rcv)
        printf("diag: got[_sys_RcvMsg]=0x%08x got[_sys_SndMsg]=0x%08x\n",
               *(unsigned *)(base + 0x0c3f00u),
               *(unsigned *)(base + 0x0c4658u));
    if (!setup || !getpno || !setinfo || !reg || !rcv) {
        printf("missing symbols\n");
        return 2;
    }

    if (sigsetjmp(jb, 1)) { printf("fault during bootstrap\n"); return 3; }
    printf("setup: %d\n", setup());
    printf("setinfo: %d\n", setinfo(want, (unsigned)getpid(),
                                   (unsigned)pthread_self(), 0));
    pno = getpno();
    printf("pno=0x%04x (requested 0x%04x)\n", pno, want);
    if (pno != want) {
        printf("STOP: _sys_GetPno() did not accept 0x%04x\n", want);
        return 3;
    }

    /* ---- ArtMsg node registration ----
     * Sw_Manager's listener table and ArtMsg's node table are separate.
     * Without a node, _sys_SndMsg/_sys_RcvMsg fail with -3 (ArtMsg -7). */
    printf("--- ArtMsg node register ---\n");
    if (!regnode) {
        printf("  ArtMsg_RegisterNode_mm21 unavailable\n");
    } else {
        r = regnode(pno, (int)getpid(), (int)pthread_self());
        printf("  ArtMsg_RegisterNode_mm21(0x%04x,%d,%d) -> %d (0x%08x)\n",
               pno, (int)getpid(), (int)pthread_self(), r, (unsigned)r);
    }

    /* ---- unregister-first recovery ---- */
    printf("--- drain stale entries (op=2 until -4) ---\n");
    if (!delivery) {
        printf("  Sw_Manager_DeliveryEntry unavailable; skipping drain\n");
    } else {
        for (k = 0; k < (int)N_OLD; k++) {
            unsigned short op = old_pnos[k];
            removed = 0;
            r = 0;
            for (it = 0; it < DRAIN_MAX; it++) {
                if (sigsetjmp(jb, 1)) {
                    printf("  pno 0x%04x: fault during drain\n", op);
                    r = -99;
                    break;
                }
                r = delivery(op, CMD_TOUCH, 2, 1, 0, 0, 0);
                if ((unsigned)r == 0xfffffffc) break;   /* -4: empty */
                if (r == 0) { removed++; continue; }
                break;                                   /* -6 etc: stop */
            }
            printf("  pno 0x%04x: removed %d, final 0x%08x%s\n",
                   op, removed, (unsigned)r,
                   ((unsigned)r == 0xfffffffc) ? " (empty)" : "");
        }
    }

    /* ---- register exactly once ---- */
    printf("--- register ---\n");
    if (sigsetjmp(jb, 1)) { printf("fault during register\n"); return 4; }
    rc = reg(want, 100, 800, 480);
    printf("Sw_Manager_registerListener_Touch(0x%04x, 100, 800, 480)"
           " -> %d (0x%08x)\n", want, rc, (unsigned)rc);
    if (rc != 0) {
        if (rc == -5)
            printf("STOP: -5 = vehicle.exe registration table still full"
                   " (FUN_001247e4, DAT_0014a7a4 > 0x1d).\n"
                   "      Not looping, not restarting vehicle.exe."
                   " A head-unit reboot is the remaining option.\n");
        else if (rc == -4)
            printf("STOP: -4 = bad arguments (interval/hres/vres)\n");
        else
            printf("STOP: unexpected server reply 0x%08x\n", (unsigned)rc);
        return 5;
    }
    registered = 1;

    /* optional self-delivery probe: send a 0x210 to our own pno so the
     * receive path can be validated without the touch hardware. */
    if (selfsend) {
        unsigned char pl[0x10];
        memset(pl, 0, sizeof(pl));
        pl[0] = 0x10; pl[1] = 0xaa; pl[2] = 0xbb; pl[3] = 0xcc;
        if (!sndmsg) {
            printf("self-send: Sw_Manager_SndMsg unavailable\n");
        } else {
            rc = sndmsg(pno, pno, MSG_TOUCH, 0x10, pl);
            printf("self-send: Sw_Manager_SndMsg(0x%04x,0x%04x,0x210)"
                   " -> %d (0x%08x)\n", pno, pno, rc, (unsigned)rc);
        }
    }

    printf("registered; listening for %d s (non-blocking, %d ms poll)\n",
           secs, POLL_US / 1000);

    /* ---- receive on this thread ---- */
    memset(rc_hist, 0, sizeof(rc_hist));
    t0 = ms();
    while (!stop_flag && (ms() - t0) < (long)secs * 1000L) {
        if (sigsetjmp(jb, 1)) { printf("fault in receive loop\n"); break; }
        r = rcv(pno, RCV_SIZE, buf, 1);
        if (r >= -4 && r <= 4) rc_hist[r + 4]++;
        else { rc_other++; if (!rc_first_other) rc_first_other = r; }
        if (r != 1) { usleep(POLL_US); continue; }

        now = ms() - t0;
        cmd = *(unsigned short *)(buf + 0x08);
        len = *(unsigned short *)(buf + 0x0a);

        if (cmd != MSG_TOUCH) {
            nbad++;
            printf("[%6ld ms] unexpected cmd 0x%04x len 0x%04x src 0x%04x\n",
                   now, cmd, len, *(unsigned short *)(buf + 0x04));
            continue;
        }

        nmsg++;
        p = buf + 0x10;
        state = p[0x02];
        press = p[0x03];
        ax = *(unsigned short *)(p + 0x04);
        ay = *(unsigned short *)(p + 0x06);
        bx = *(unsigned short *)(p + 0x08);
        by = *(unsigned short *)(p + 0x0a);

        printf("[%6ld ms] 0x210 #%d len=0x%04x\n", now, nmsg, len);
        hexdump("hdr", buf, 0x10);
        hexdump("pay", p, 0x10);
        printf("           state=0x%02x press=0x%02x"
               " A=(%u,%u) B=(%u,%u)\n",
               state, press, ax, ay, bx, by);
    }

    if (stop_flag)
        printf("signal received; shutting down\n");
    else
        printf("timeout reached; shutting down\n");

    /* ---- clean unregister ---- */
    if (registered && unreg) {
        if (sigsetjmp(jb, 1)) {
            printf("fault during unregister\n");
        } else {
            unreg(want);
            printf("unregistered 0x%04x\n", want);
        }
    }

    printf("rcv histogram:");
    for (i = 0; i < 9; i++)
        if (rc_hist[i])
            printf(" %d=%d", i - 4, rc_hist[i]);
    if (rc_other)
        printf(" other=%d(first 0x%08x)", rc_other, (unsigned)rc_first_other);
    printf("\n");
    printf("summary: %d 0x210 messages, %d unexpected, %ld ms\n",
           nmsg, nbad, ms() - t0);
    printf("done\n");
    return 0;
}