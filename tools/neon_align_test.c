/*
 * neon_align_test - does this QNX 6.5 kernel permit unaligned NEON
 * element/structure loads?
 *
 * On ARMv7-A an unaligned VLD1/VST1 faults when SCTLR.A == 1.  libavc's
 * NEON kernels rely on unaligned VLD1 (they are handed odd luma pointers
 * for fractional-pel motion compensation), so if this test faults at
 * stage 2 the decoder cannot use those kernels unmodified.
 */
#include <stdio.h>
#include <string.h>
#include <signal.h>
#include <ucontext.h>
#include <unistd.h>

static volatile int stage;

static void onFault(int sig, siginfo_t *si, void *uc) {
    ucontext_t *u = (ucontext_t *)uc;
    char buf[192];
    int n = snprintf(buf, sizeof(buf),
                     "FAULT stage=%d sig=%d addr=%p pc=%08x\n", stage, sig,
                     si->si_addr, u->uc_mcontext.cpu.gpr[15]);
    write(2, buf, n);
    _exit(1);
}

int main(void) {
    static unsigned char src[512];
    unsigned int out[8];
    memset(src, 0x5a, sizeof(src));

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_sigaction = onFault;
    sa.sa_flags = SA_SIGINFO;
    sigaction(SIGSEGV, &sa, NULL);
    sigaction(SIGBUS, &sa, NULL);
    sigaction(SIGILL, &sa, NULL);

    /* 1: aligned vld1.32 */
    stage = 1;
    asm volatile("vld1.32 {d0-d1}, [%0]\n\t"
                 "vst1.32 {d0-d1}, [%1]"
                 :
                 : "r"(src), "r"(out)
                 : "d0", "d1", "memory");
    printf("stage1 aligned vld1.32 ok out0=%08x\n", out[0]);

    /* 2: odd-address vld1.32 (what libavc's inter-pred kernels do) */
    stage = 2;
    asm volatile("vld1.32 {d0-d1}, [%0]\n\t"
                 "vst1.32 {d0-d1}, [%1]"
                 :
                 : "r"(src + 1), "r"(out)
                 : "d0", "d1", "memory");
    printf("stage2 odd vld1.32 ok out0=%08x\n", out[0]);

    /* 3: odd-address vld1.8 */
    stage = 3;
    asm volatile("vld1.8 {d0}, [%0]\n\t"
                 "vst1.8 {d0}, [%1]"
                 :
                 : "r"(src + 3), "r"(out)
                 : "d0", "memory");
    printf("stage3 odd vld1.8 ok out0=%08x\n", out[0]);

    /* 4: odd-address vld1.16 */
    stage = 4;
    asm volatile("vld1.16 {d0}, [%0]\n\t"
                 "vst1.16 {d0}, [%1]"
                 :
                 : "r"(src + 3), "r"(out)
                 : "d0", "memory");
    printf("stage4 odd vld1.16 ok out0=%08x\n", out[0]);

    /* 5: plain unaligned scalar load for comparison */
    stage = 5;
    unsigned int v;
    memcpy(&v, src + 5, 4);
    printf("stage5 scalar load ok v=%08x\n", v);

    printf("all ok\n");
    return 0;
}