/* touch_overlay: fullscreen live touch diagnostic for the 13.5CY panel.
 *
 * usage: touch_overlay [seconds] [pno] [zorder] [options]
 *
 *   seconds  bounded run time, default 120
 *   pno      ACUA node number, default 0x7f02
 *   zorder   Screen z-order, default 2000000 (above aa-app's 1000000)
 *
 * options
 *
 *   -t, --takeover   before registering, snapshot every native touch
 *                    listener out of vehicle.exe's table and unregister
 *                    it, so the stock UI stops reacting to the panel.
 *                    Everything removed is re-registered on exit.
 *   -r, --restore    do not run: read /tmp/touch_regs.bak and put back
 *                    any touch listener that is missing from the live
 *                    table.  Use this after a crash or SIGKILL.
 *   -T, --regtest    do not run: snapshot, unregister, restore, then
 *                    diff the table against the snapshot.  Proves the
 *                    restore path without running the overlay.
 *   --only <pno>     with --regtest, restrict the unregister step to
 *                    one node.
 *   -q, --quiet      suppress the per-message line.
 *
 * What it does
 *
 *   1. Bootstrap libacua exactly like acua_touchlisten.c:
 *        dlopen libcpp.so.4 / libacua.so, GOT repair,
 *        _sys_SetupMM21API, _sys_SetThreadInfo,
 *        ArtMsg_RegisterNode_mm21 (needed or every send/recv is -3).
 *
 *   2. Drain stale listener entries for the pnos the old probes used and
 *      for our own pno, then register ONCE with
 *      Sw_Manager_registerListener_Touch(pno, 100, 800, 480).
 *      -5 means the table is full: report and stop, never loop.
 *
 *   2b. With --takeover, read vehicle.exe's listener table through
 *      /proc/<pid>/as, write it to /tmp/touch_regs.bak, and unregister
 *      every other node that listens to group 0x80000040.  That is the
 *      whole native touch path: kingdom.exe (0x01f0) and naviproxy.exe
 *      (0x0444).  Their other groups (0x80000041/0x80000042) are left
 *      alone, because Sw_Manager_DeliveryEntry(op=2) matches on pno AND
 *      group.  On exit the removed entries are registered again, with
 *      Sw_Manager_DeliveryEntry_Local for the entries whose +0x10 byte
 *      is 1: vehicle.exe has two registration paths and they differ
 *      only in that byte, so a normal call would silently convert
 *      kingdom.exe's local listener into a second 0x210 subscriber.
 *
 *   3. Open an 800x480 libscreen window at the requested z-order and paint
 *      a live view of the panel:
 *        - crosshair + marker at the last touch point
 *        - fading trail of recent points
 *        - panel with X/Y, press/move/release state, message counters,
 *          the raw 16-byte 0x210 payload, and observed min/max
 *        - bottom bar with pno, rate, receive rc and uptime
 *
 *   4. Poll _sys_RcvMsg(pno, 0x410, buf, 1) non-blocking on the SAME
 *      thread that was registered, repaint on change (and at least 4 Hz),
 *      for at most `seconds`.
 *
 *   5. SIGINT/SIGTERM and the timeout both fall through to a clean
 *      unregister before exit.
 *
 * Payload layout (empirically confirmed against the live panel):
 *
 *   pay[0]     = 0x10        record length
 *   pay[1..3]  = 0
 *   pay[4]     = state       1 = move, 2 = press, 4 = release
 *   pay[5]     = flags       always 0 so far
 *   pay[6..7]  = 0
 *   pay[8..9]  = X           little endian, already scaled to 0..799
 *   pay[10..11]= Y           little endian, already scaled to 0..479
 *   pay[12..13]= 0
 *   pay[14..15]= 0x01df      constant (479)
 *
 * The panel scans out B,G,R,A even though the window is declared
 * SCREEN_FORMAT_RGBA8888, so every pixel is written in that order.
 *
 * Hard rules honoured: no /dev/i2c4, no libscreen touch input, no
 * kingdom.exe restart, no writes to /fs/sd0.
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

#include <screen/screen.h>

#include "acua_gotfix.h"

#define OFF_GETPNO  0x6a584u   /* _sys_GetPno st_value (file offset) */

#define CMD_TOUCH   0x80000040u
#define MSG_TOUCH   0x210
#define RCV_SIZE    0x410
#define DEFAULT_PNO 0x7f02
#define DRAIN_MAX   40
#define POLL_US     5000       /* 5 ms between non-blocking polls */

#define SCR_W 800
#define SCR_H 480

/* ---- libacua entry points ------------------------------------------- */

typedef int  (*fn_setup)(void);
typedef unsigned short (*fn_getpno)(void);
typedef int  (*fn_setinfo)(unsigned short, unsigned, unsigned, unsigned);
typedef int  (*fn_reg)(unsigned short, unsigned, unsigned short,
                       unsigned short);
typedef void (*fn_unreg)(unsigned short);
typedef int  (*fn_delivery)(unsigned short, unsigned, unsigned char,
                            unsigned char, unsigned short, unsigned short,
                            unsigned short);
typedef int  (*fn_delivery_local)(unsigned short, unsigned, unsigned char,
                                  unsigned char);
typedef int  (*fn_rcv)(unsigned short, unsigned short, void *, int);
typedef int  (*fn_regnode)(unsigned, int, int);

static void *H;
static unsigned base;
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
    unsigned *g = uc->uc_mcontext.cpu.gpr;
    (void)sig;
    fault_flag = 1;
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

/* ---- framebuffer ---------------------------------------------------- */

static unsigned char *g_fb;
static int g_stride;

static void px(int x, int y, unsigned r, unsigned g, unsigned b)
{
    unsigned char *p;
    if ((unsigned)x >= SCR_W || (unsigned)y >= SCR_H) return;
    p = g_fb + (size_t)y * g_stride + (size_t)x * 4;
    p[0] = (unsigned char)b;
    p[1] = (unsigned char)g;
    p[2] = (unsigned char)r;
    p[3] = 0xff;
}

static void rect(int x0, int y0, int w, int h,
                 unsigned r, unsigned g, unsigned b)
{
    int x, y;
    for (y = y0; y < y0 + h; y++)
        for (x = x0; x < x0 + w; x++)
            px(x, y, r, g, b);
}

static void frame_rect(int x0, int y0, int w, int h, int t,
                       unsigned r, unsigned g, unsigned b)
{
    rect(x0, y0, w, t, r, g, b);
    rect(x0, y0 + h - t, w, t, r, g, b);
    rect(x0, y0, t, h, r, g, b);
    rect(x0 + w - t, y0, t, h, r, g, b);
}

static void hline(int x0, int x1, int y, unsigned r, unsigned g, unsigned b)
{
    int x;
    if (x1 < x0) { int t = x0; x0 = x1; x1 = t; }
    for (x = x0; x <= x1; x++) px(x, y, r, g, b);
}

static void vline(int x, int y0, int y1, unsigned r, unsigned g, unsigned b)
{
    int y;
    if (y1 < y0) { int t = y0; y0 = y1; y1 = t; }
    for (y = y0; y <= y1; y++) px(x, y, r, g, b);
}

static void line(int x0, int y0, int x1, int y1,
                 unsigned r, unsigned g, unsigned b)
{
    int dx = x1 - x0, dy = y1 - y0;
    int sx = dx < 0 ? -1 : 1, sy = dy < 0 ? -1 : 1;
    int err, e2;
    if (dx < 0) dx = -dx;
    if (dy < 0) dy = -dy;
    err = dx - dy;
    for (;;) {
        px(x0, y0, r, g, b);
        if (x0 == x1 && y0 == y1) break;
        e2 = err * 2;
        if (e2 > -dy) { err -= dy; x0 += sx; }
        if (e2 < dx)  { err += dx; y0 += sy; }
    }
}

static void circle(int cx, int cy, int rad,
                   unsigned r, unsigned g, unsigned b)
{
    int x = rad, y = 0, err = 1 - rad;
    while (x >= y) {
        px(cx + x, cy + y, r, g, b); px(cx + y, cy + x, r, g, b);
        px(cx - y, cy + x, r, g, b); px(cx - x, cy + y, r, g, b);
        px(cx - x, cy - y, r, g, b); px(cx - y, cy - x, r, g, b);
        px(cx + y, cy - x, r, g, b); px(cx + x, cy - y, r, g, b);
        y++;
        if (err < 0) err += 2 * y + 1;
        else { x--; err += 2 * (y - x) + 1; }
    }
}

static void disc(int cx, int cy, int rad,
                 unsigned r, unsigned g, unsigned b)
{
    int x, y;
    for (y = -rad; y <= rad; y++)
        for (x = -rad; x <= rad; x++)
            if (x * x + y * y <= rad * rad)
                px(cx + x, cy + y, r, g, b);
}

/* ---- 5x7 font ------------------------------------------------------- */

static const char FONT_CHARS[] =
    " !#%()*+,-./0123456789:=?ABCDEFGHIJKLMNOPQRSTUVWXYZ[]_";

static const unsigned char FONT_DATA[][5] = {
    {0x00,0x00,0x00,0x00,0x00}, /*   */
    {0x00,0x00,0x5F,0x00,0x00}, /* ! */
    {0x14,0x7F,0x14,0x7F,0x14}, /* # */
    {0x23,0x13,0x08,0x64,0x62}, /* % */
    {0x00,0x1C,0x22,0x41,0x00}, /* ( */
    {0x00,0x41,0x22,0x1C,0x00}, /* ) */
    {0x14,0x08,0x3E,0x08,0x14}, /* * */
    {0x08,0x08,0x3E,0x08,0x08}, /* + */
    {0x00,0x50,0x30,0x00,0x00}, /* , */
    {0x08,0x08,0x08,0x08,0x08}, /* - */
    {0x00,0x60,0x60,0x00,0x00}, /* . */
    {0x20,0x10,0x08,0x04,0x02}, /* / */
    {0x3E,0x51,0x49,0x45,0x3E}, /* 0 */
    {0x00,0x42,0x7F,0x40,0x00}, /* 1 */
    {0x42,0x61,0x51,0x49,0x46}, /* 2 */
    {0x21,0x41,0x45,0x4B,0x31}, /* 3 */
    {0x18,0x14,0x12,0x7F,0x10}, /* 4 */
    {0x27,0x45,0x45,0x45,0x39}, /* 5 */
    {0x3C,0x4A,0x49,0x49,0x30}, /* 6 */
    {0x01,0x71,0x09,0x05,0x03}, /* 7 */
    {0x36,0x49,0x49,0x49,0x36}, /* 8 */
    {0x06,0x49,0x49,0x29,0x1E}, /* 9 */
    {0x00,0x36,0x36,0x00,0x00}, /* : */
    {0x14,0x14,0x14,0x14,0x14}, /* = */
    {0x02,0x01,0x51,0x09,0x06}, /* ? */
    {0x7E,0x11,0x11,0x11,0x7E}, /* A */
    {0x7F,0x49,0x49,0x49,0x36}, /* B */
    {0x3E,0x41,0x41,0x41,0x22}, /* C */
    {0x7F,0x41,0x41,0x22,0x1C}, /* D */
    {0x7F,0x49,0x49,0x49,0x41}, /* E */
    {0x7F,0x09,0x09,0x09,0x01}, /* F */
    {0x3E,0x41,0x49,0x49,0x7A}, /* G */
    {0x7F,0x08,0x08,0x08,0x7F}, /* H */
    {0x00,0x41,0x7F,0x41,0x00}, /* I */
    {0x20,0x40,0x41,0x3F,0x01}, /* J */
    {0x7F,0x08,0x14,0x22,0x41}, /* K */
    {0x7F,0x40,0x40,0x40,0x40}, /* L */
    {0x7F,0x02,0x0C,0x02,0x7F}, /* M */
    {0x7F,0x04,0x08,0x10,0x7F}, /* N */
    {0x3E,0x41,0x41,0x41,0x3E}, /* O */
    {0x7F,0x09,0x09,0x09,0x06}, /* P */
    {0x3E,0x41,0x51,0x21,0x5E}, /* Q */
    {0x7F,0x09,0x19,0x29,0x46}, /* R */
    {0x46,0x49,0x49,0x49,0x31}, /* S */
    {0x01,0x01,0x7F,0x01,0x01}, /* T */
    {0x3F,0x40,0x40,0x40,0x3F}, /* U */
    {0x1F,0x20,0x40,0x20,0x1F}, /* V */
    {0x7F,0x20,0x18,0x20,0x7F}, /* W */
    {0x63,0x14,0x08,0x14,0x63}, /* X */
    {0x07,0x08,0x70,0x08,0x07}, /* Y */
    {0x61,0x51,0x49,0x45,0x43}, /* Z */
    {0x00,0x7F,0x41,0x41,0x00}, /* [ */
    {0x00,0x41,0x41,0x7F,0x00}, /* ] */
    {0x40,0x40,0x40,0x40,0x40}, /* _ */
};

static void text(int x, int y, int sc, const char *s,
                 unsigned r, unsigned g, unsigned b)
{
    for (; *s; s++) {
        const char *f = strchr(FONT_CHARS, *s);
        int idx = f ? (int)(f - FONT_CHARS) : 0;
        int col, row;
        for (col = 0; col < 5; col++) {
            unsigned char bits = FONT_DATA[idx][col];
            for (row = 0; row < 7; row++)
                if (bits & (1 << row))
                    rect(x + col * sc, y + row * sc, sc, sc, r, g, b);
        }
        x += 6 * sc;
    }
}

/* ---- touch state ---------------------------------------------------- */

static int g_nmsg, g_nbad, g_lastrc = -99;
static int g_state;              /* 0 idle, 1 move, 2 press, 4 release */
static int g_x = SCR_W / 2, g_y = SCR_H / 2;
static int g_have;
static unsigned char g_pay[16];
static int g_minx = 9999, g_miny = 9999, g_maxx = -1, g_maxy = -1;
static int g_rate, g_rate_cnt;
static long g_rate_t;
static long g_t0;

#define TRAIL 48
static int tr_x[TRAIL], tr_y[TRAIL], tr_s[TRAIL];
static int tr_n, tr_head;

static const char *state_name(int s)
{
    switch (s) {
    case 2: return "PRESS";
    case 1: return "MOVE";
    case 4: return "RELEASE";
    default: return "IDLE";
    }
}

static void state_colour(int s, unsigned *r, unsigned *g, unsigned *b)
{
    switch (s) {
    case 2: *r = 60;  *g = 255; *b = 90;  break;   /* press  green  */
    case 1: *r = 255; *g = 220; *b = 40;  break;   /* move   yellow */
    case 4: *r = 255; *g = 70;  *b = 60;  break;   /* release red   */
    default:*r = 130; *g = 140; *b = 160; break;   /* idle   grey   */
    }
}

/* ---- render --------------------------------------------------------- */

static void render(unsigned short pno)
{
    unsigned r, g, b;
    char buf[128];
    int i, x, y;
    long up = ms() - g_t0;

    state_colour(g_state, &r, &g, &b);

    /* background */
    rect(0, 0, SCR_W, SCR_H, 10, 12, 18);

    /* grid */
    for (x = 100; x < SCR_W; x += 100)
        vline(x, 0, SCR_H - 1, 26, 30, 40);
    for (y = 100; y < SCR_H; y += 100)
        hline(0, SCR_W - 1, y, 26, 30, 40);

    /* trail */
    for (i = 0; i < tr_n; i++) {
        int k = (tr_head - 1 - i + TRAIL * 2) % TRAIL;
        int age = i;
        unsigned t = (unsigned)(220 - age * 4);
        unsigned cr, cg, cb;
        state_colour(tr_s[k], &cr, &cg, &cb);
        if (t < 40) t = 40;
        rect(tr_x[k] - 2, tr_y[k] - 2, 5, 5,
             cr * t / 255, cg * t / 255, cb * t / 255);
    }

    /* crosshair */
    vline(g_x, 0, SCR_H - 1, r, g, b);
    hline(0, SCR_W - 1, g_y, r, g, b);

    /* marker */
    circle(g_x, g_y, 26, r, g, b);
    circle(g_x, g_y, 27, r, g, b);
    if (g_state == 2)
        disc(g_x, g_y, 9, r, g, b);
    else
        disc(g_x, g_y, 5, r, g, b);

    /* coordinate label next to the marker, kept on screen */
    {
        int lx = g_x + 34, ly = g_y - 34;
        if (lx > SCR_W - 120) lx = g_x - 34 - 120;
        if (ly < 4) ly = 4;
        if (ly > SCR_H - 20) ly = SCR_H - 20;
        sprintf(buf, "%d,%d", g_x, g_y);
        text(lx, ly, 2, buf, 255, 255, 255);
    }

    /* ---- info panel, top left ---- */
    rect(8, 8, 384, 168, 20, 23, 30);
    frame_rect(8, 8, 384, 168, 2, 70, 82, 104);

    text(18, 16, 2, "TOUCH DIAG", 230, 236, 245);
    sprintf(buf, "PNO %04X", pno);
    text(230, 19, 1, buf, 140, 150, 168);

    if (g_have) {
        sprintf(buf, "X %d  Y %d", g_x, g_y);
        text(18, 42, 3, buf, 255, 255, 255);
        text(18, 74, 3, state_name(g_state), r, g, b);
    } else {
        text(18, 42, 3, "X ---  Y ---", 120, 130, 150);
        text(18, 74, 3, "WAITING", 120, 130, 150);
    }

    sprintf(buf, "MSG %d  BAD %d  RC %d", g_nmsg, g_nbad, g_lastrc);
    text(18, 108, 1, buf, 170, 180, 200);

    if (g_have) {
        sprintf(buf, "PAY %02X %02X %02X %02X %02X %02X %02X %02X",
                g_pay[0], g_pay[1], g_pay[2], g_pay[3],
                g_pay[4], g_pay[5], g_pay[6], g_pay[7]);
        text(18, 122, 1, buf, 150, 200, 150);
        sprintf(buf, "    %02X %02X %02X %02X %02X %02X %02X %02X",
                g_pay[8], g_pay[9], g_pay[10], g_pay[11],
                g_pay[12], g_pay[13], g_pay[14], g_pay[15]);
        text(18, 134, 1, buf, 150, 200, 150);
    } else {
        text(18, 122, 1, "PAY (no 0x210 yet)", 100, 110, 130);
    }

    if (g_maxx >= 0) {
        sprintf(buf, "MIN %d,%d  MAX %d,%d", g_minx, g_miny, g_maxx, g_maxy);
        text(18, 150, 1, buf, 140, 150, 168);
    }

    /* ---- bottom bar ---- */
    rect(0, SCR_H - 26, SCR_W, 26, 20, 23, 30);
    vline(0, SCR_H - 26, SCR_H - 1, 70, 82, 104);
    sprintf(buf, "PNO %04X  %d MSG/S  RC %d  UP %ld.%ldS  CTRL-C STOPS",
            pno, g_rate, g_lastrc, up / 1000, (up % 1000) / 100);
    text(10, SCR_H - 20, 1, buf, 170, 180, 200);
}

/* ---- native listener table ------------------------------------------ */

#define REG_COUNT   0x14a7a4u   /* u16 entry count in vehicle.exe */
#define REG_BASE    0x14a7a8u   /* 30 records, stride 0x18 */
#define REG_STRIDE  0x18
#define REG_MAX     30
#define SNAP_PATH   "/tmp/touch_regs.bak"

typedef struct {
    unsigned       group;
    unsigned short pno, interval, hres, vres;
    unsigned char  flag, op;
    unsigned char  dispatch;   /* entry+0x10: 0 = normal 0x210, 1 = local */
    unsigned char  removed;
} reg_ent;

static int as_open(int pid)
{
    char path[64];
    snprintf(path, sizeof(path), "/proc/%d/as", pid);
    return open(path, O_RDONLY);
}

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

/* Read vehicle.exe's listener table.  Returns the entry count, or -1. */
static int read_regs(int pid, reg_ent *out, int max)
{
    unsigned char b[REG_MAX * REG_STRIDE];
    unsigned char c[4];
    unsigned cnt;
    int fd, i, n;

    fd = as_open(pid);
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
        out[i].removed  = 0;
    }
    return (int)cnt;
}

static int pid_looks_like_vehicle(int pid)
{
    reg_ent e[REG_MAX];
    int n = read_regs(pid, e, REG_MAX);
    if (n <= 0) return 0;
    if (e[0].group != CMD_TOUCH && e[0].group != 0x80000041u &&
        e[0].group != 0x80000042u) return 0;
    return e[0].pno != 0;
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
    if (pid > 0) return pid;

    {
        DIR *d = opendir("/proc");
        struct dirent *de;
        if (d) {
            while ((de = readdir(d)) != NULL) {
                int p = atoi(de->d_name);
                if (p <= 0) continue;
                if (pid_looks_like_vehicle(p)) { pid = p; break; }
            }
            closedir(d);
        }
    }
    return pid;
}

static int snap_write(int pid, const reg_ent *e, int n)
{
    FILE *f = fopen(SNAP_PATH, "w");
    int i;
    if (!f) return -1;
    fprintf(f, "# touch_overlay listener snapshot, vehicle.exe pid %d\n", pid);
    fprintf(f, "# idx group      pno  interval hres vres flag op disp\n");
    for (i = 0; i < n; i++)
        fprintf(f, "%d %08x %04x %u %u %u %u %u %u\n", i, e[i].group,
                e[i].pno, e[i].interval, e[i].hres, e[i].vres,
                e[i].flag, e[i].op, e[i].dispatch);
    fclose(f);
    return 0;
}

static int snap_read(reg_ent *out, int max, int *pid)
{
    FILE *f = fopen(SNAP_PATH, "r");
    char line[256];
    int n = 0;

    if (!f) return -1;
    while (fgets(line, sizeof(line), f)) {
        unsigned idx, g, p, iv, hr, vr, fl, op, dp;
        if (line[0] == '#') {
            int p2;
            if (pid && sscanf(line, "# touch_overlay listener snapshot,"
                              " vehicle.exe pid %d", &p2) == 1)
                *pid = p2;
            continue;
        }
        if (sscanf(line, "%u %x %x %u %u %u %u %u %u", &idx, &g, &p, &iv,
                   &hr, &vr, &fl, &op, &dp) != 9)
            continue;
        if (n >= max) break;
        out[n].group    = g;
        out[n].pno      = (unsigned short)p;
        out[n].interval = (unsigned short)iv;
        out[n].hres     = (unsigned short)hr;
        out[n].vres     = (unsigned short)vr;
        out[n].flag     = (unsigned char)fl;
        out[n].op       = (unsigned char)op;
        out[n].dispatch = (unsigned char)dp;
        out[n].removed  = 0;
        n++;
    }
    fclose(f);
    return n;
}

/* Put back every group-0x80000040 entry that is missing from the live
 * table.  Idempotent: an entry that is already there is skipped, so this
 * is safe to run twice and safe to run after a crash.
 *
 * The dispatch byte decides which API to use.  vehicle.exe has two
 * registration paths that differ only in that byte:
 *
 *   cmd 0x104 -> FUN_001247e4  dispatch 0, keeps interval/hres/vres
 *   cmd 0x106 -> FUN_00124614  dispatch 1, forces interval/hres/vres 0
 *
 * kingdom.exe registers the same pno twice, once each way, so both
 * variants have to be reproduced or its touch handling changes. */
static int restore_entries(fn_delivery d, fn_delivery_local dl, int pid,
                           reg_ent *e, int n, int only_removed)
{
    reg_ent cur[REG_MAX];
    int nc, i, j, ok = 0, skip = 0, bad = 0;

    nc = read_regs(pid, cur, REG_MAX);
    if (nc < 0) {
        printf("restore: cannot read listener table\n");
        return -1;
    }

    for (i = 0; i < n; i++) {
        int r, dup = 0;
        if (e[i].group != CMD_TOUCH) continue;
        if (only_removed && !e[i].removed) continue;
        for (j = 0; j < nc; j++)
            if (cur[j].group == e[i].group && cur[j].pno == e[i].pno &&
                cur[j].interval == e[i].interval &&
                cur[j].hres == e[i].hres && cur[j].vres == e[i].vres &&
                cur[j].dispatch == e[i].dispatch) {
                dup = 1;
                break;
            }
        if (dup) { skip++; continue; }
        if (e[i].dispatch) {
            if (!dl) {
                bad++;
                printf("restore: 0x%04x group 0x%08x local, but"
                       " DeliveryEntry_Local is unavailable\n",
                       e[i].pno, e[i].group);
                continue;
            }
            r = dl(e[i].pno, e[i].group, 1, e[i].flag);
        } else {
            r = d(e[i].pno, e[i].group, 1, e[i].flag, e[i].interval,
                  e[i].hres, e[i].vres);
        }
        if (r == 0) {
            ok++;
            printf("restore: 0x%04x group 0x%08x %s iv %u %ux%u -> ok\n",
                   e[i].pno, e[i].group,
                   e[i].dispatch ? "local" : "normal",
                   e[i].interval, e[i].hres, e[i].vres);
        } else {
            bad++;
            printf("restore: 0x%04x group 0x%08x %s -> %d\n",
                   e[i].pno, e[i].group,
                   e[i].dispatch ? "local" : "normal", r);
        }
    }
    printf("restore: %d re-registered, %d already present, %d failed\n",
           ok, skip, bad);
    return bad ? -1 : 0;
}

/* Compare two tables as multisets: registration appends, so a restored
 * entry legitimately moves to a new index.  Only a field that actually
 * differs counts. */
static int same_ent(const reg_ent *a, const reg_ent *b)
{
    return a->group == b->group && a->pno == b->pno &&
           a->flag == b->flag && a->op == b->op &&
           a->interval == b->interval && a->hres == b->hres &&
           a->vres == b->vres && a->dispatch == b->dispatch;
}

static int diff_regs(const reg_ent *a, int na, const reg_ent *b, int nb)
{
    char used[REG_MAX];
    int i, j, diffs = 0;

    memset(used, 0, sizeof(used));
    for (i = 0; i < na; i++) {
        int found = 0;
        for (j = 0; j < nb; j++)
            if (!used[j] && same_ent(&a[i], &b[j])) {
                used[j] = 1;
                found = 1;
                break;
            }
        if (!found) {
            printf("diff: missing 0x%08x/0x%04x f%u o%u iv%u %ux%u d%u\n",
                   a[i].group, a[i].pno, a[i].flag, a[i].op,
                   a[i].interval, a[i].hres, a[i].vres, a[i].dispatch);
            diffs++;
        }
    }
    for (j = 0; j < nb; j++)
        if (!used[j]) {
            printf("diff: extra 0x%08x/0x%04x f%u o%u iv%u %ux%u d%u\n",
                   b[j].group, b[j].pno, b[j].flag, b[j].op,
                   b[j].interval, b[j].hres, b[j].vres, b[j].dispatch);
            diffs++;
        }
    return diffs;
}

/* ---- main ----------------------------------------------------------- */

int main(int argc, char **argv)
{
    struct sigaction sa, st;
    fn_setup    setup;
    fn_getpno   getpno;
    fn_setinfo  setinfo;
    fn_reg      reg;
    fn_unreg    unreg;
    fn_delivery delivery;
    fn_delivery_local delivery_local;
    fn_rcv      rcv;
    fn_regnode  regnode;

    unsigned short want, pno;
    unsigned char buf[RCV_SIZE];
    unsigned short old_pnos[3];
    int n_old = 0;

    int secs, rc, r, k, it, i;
    int removed;
    volatile int registered = 0;
    long last_render = 0, now;
    int dirty = 1;

    screen_context_t ctx = 0;
    screen_display_t disp = 0;
    screen_window_t win = 0;
    screen_buffer_t bufs[3] = {0, 0, 0};
    int nbuf = 3, cur = 0, screen_ok = 0;
    int zorder;

    int takeover = 0, restore_only = 0, quiet = 0, regtest = 0;
    unsigned only_pno = 0;
    int ai[3], nai = 0;
    int vpid = 0;
    reg_ent snap[REG_MAX];
    int nsnap = 0, have_snap = 0;
    int exit_code = 0;

    setvbuf(stdout, NULL, _IOLBF, 0);

    for (i = 1; i < argc; i++) {
        if (argv[i][0] == '-') {
            if (!strcmp(argv[i], "-t") || !strcmp(argv[i], "--takeover"))
                takeover = 1;
            else if (!strcmp(argv[i], "-r") || !strcmp(argv[i], "--restore"))
                restore_only = 1;
            else if (!strcmp(argv[i], "-q") || !strcmp(argv[i], "--quiet"))
                quiet = 1;
            else if (!strcmp(argv[i], "-T") || !strcmp(argv[i], "--regtest"))
                regtest = 1;
            else if (!strcmp(argv[i], "--only") && i + 1 < argc)
                only_pno = (unsigned)strtoul(argv[++i], 0, 0);
            else {
                printf("unknown option %s\n", argv[i]);
                return 1;
            }
        } else if (nai < 3) {
            ai[nai++] = i;
        }
    }

    secs = nai > 0 ? atoi(argv[ai[0]]) : 120;
    if (secs < 1)    secs = 1;
    if (secs > 3600) secs = 3600;
    want = nai > 1 ? (unsigned short)strtoul(argv[ai[1]], 0, 0) : DEFAULT_PNO;
    zorder = nai > 2 ? atoi(argv[ai[2]]) : 2000000;

    printf("touch_overlay: %d s, pno 0x%04x, zorder %d%s%s\n",
           secs, want, zorder, takeover ? ", takeover" : "",
           restore_only ? ", restore" : "");

    memset(&st, 0, sizeof(st));
    st.sa_handler = on_stop;
    sigemptyset(&st.sa_mask);
    sigaction(SIGINT, &st, NULL);
    sigaction(SIGTERM, &st, NULL);

    memset(&sa, 0, sizeof(sa));
    sa.sa_sigaction = on_fault;
    sa.sa_flags = SA_SIGINFO;
    sigaction(SIGSEGV, &sa, NULL);
    sigaction(SIGBUS, &sa, NULL);

    /* ---- bootstrap ---- */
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
    delivery_local =
        (fn_delivery_local)dlsym(H, "Sw_Manager_DeliveryEntry_Local");
    rcv      = (fn_rcv)dlsym(H, "_sys_RcvMsg");
    regnode  = (fn_regnode)dlsym(H, "ArtMsg_RegisterNode_mm21");

    if (!setup || !getpno || !setinfo || !reg || !rcv) {
        printf("missing symbols\n");
        return 2;
    }

    /* ---- --restore: put back whatever is missing, then leave ---- */
    if (restore_only) {
        int n, prc;
        if (!delivery) {
            printf("restore: DeliveryEntry unavailable\n");
            return 2;
        }
        vpid = find_vehicle_pid();
        if (vpid <= 0) {
            printf("restore: cannot locate vehicle.exe\n");
            return 3;
        }
        n = snap_read(snap, REG_MAX, 0);
        if (n <= 0) {
            printf("restore: %s missing or empty\n", SNAP_PATH);
            return 4;
        }
        printf("restore: %s, %d entries, vehicle.exe pid %d\n",
               SNAP_PATH, n, vpid);
        prc = restore_entries(delivery, delivery_local, vpid, snap, n, 0);
        return prc == 0 ? 0 : 5;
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

    if (!regnode) {
        printf("ArtMsg_RegisterNode_mm21 unavailable\n");
    } else {
        r = regnode(pno, (int)getpid(), (int)pthread_self());
        printf("ArtMsg_RegisterNode_mm21 -> %d\n", r);
    }

    /* ---- drain stale entries: old probe pnos + our own ---- */
    old_pnos[n_old++] = 0x7f01;
    old_pnos[n_old++] = 0x0000;
    if (want != 0x7f01 && want != 0x0000) old_pnos[n_old++] = want;

    if (delivery && !regtest) {
        for (k = 0; k < n_old; k++) {
            unsigned short op = old_pnos[k];
            removed = 0;
            r = 0;
            for (it = 0; it < DRAIN_MAX; it++) {
                if (sigsetjmp(jb, 1)) { r = -99; break; }
                r = delivery(op, CMD_TOUCH, 2, 1, 0, 0, 0);
                if ((unsigned)r == 0xfffffffc) break;
                if (r == 0) { removed++; continue; }
                break;
            }
            printf("drain 0x%04x: removed %d, final 0x%08x%s\n",
                   op, removed, (unsigned)r,
                   ((unsigned)r == 0xfffffffc) ? " (empty)" : "");
        }
    }

    /* ---- --regtest: remove the native touch listeners, put them
     straight back, and diff the table against the snapshot.  This
     proves the restore path without running the overlay. ---- */
    if (regtest) {
        reg_ent mid[REG_MAX], after[REG_MAX];
        unsigned short done[REG_MAX];
        int ndone = 0, nm, na2, i2, j2;

        if (!delivery) {
            printf("regtest: DeliveryEntry unavailable\n");
            return 6;
        }
        vpid = find_vehicle_pid();
        if (vpid <= 0) {
            printf("regtest: cannot locate vehicle.exe\n");
            return 6;
        }
        nsnap = read_regs(vpid, snap, REG_MAX);
        if (nsnap <= 0) {
            printf("regtest: cannot read listener table of pid %d\n", vpid);
            return 6;
        }
        printf("regtest: vehicle.exe pid %d, %d entries\n", vpid, nsnap);
        for (i = 0; i < nsnap; i++)
            printf("  [%2d] group 0x%08x pno 0x%04x f%u o%u iv %u %ux%u"
                   " d%u\n", i, snap[i].group, snap[i].pno, snap[i].flag,
                   snap[i].op, snap[i].interval, snap[i].hres,
                   snap[i].vres, snap[i].dispatch);
        if (snap_write(vpid, snap, nsnap) != 0)
            printf("regtest: WARNING cannot write %s\n", SNAP_PATH);

        for (i = 0; i < nsnap; i++) {
            if (snap[i].group != CMD_TOUCH || snap[i].pno == want) continue;
            if (only_pno && snap[i].pno != only_pno) continue;
            for (j2 = 0; j2 < ndone; j2++)
                if (done[j2] == snap[i].pno) break;
            if (j2 < ndone) continue;
            done[ndone++] = snap[i].pno;
            r = delivery(snap[i].pno, CMD_TOUCH, 2, 1, 0, 0, 0);
            printf("regtest: unregister 0x%04x -> %d\n", snap[i].pno, r);
            if (r == 0)
                for (j2 = 0; j2 < nsnap; j2++)
                    if (snap[j2].pno == snap[i].pno &&
                        snap[j2].group == CMD_TOUCH)
                        snap[j2].removed = 1;
        }

        nm = read_regs(vpid, mid, REG_MAX);
        printf("regtest: %d entries after unregister\n", nm);
        for (i = 0; i < nm; i++)
            printf("  [%2d] group 0x%08x pno 0x%04x f%u o%u iv %u %ux%u"
                   " d%u\n", i, mid[i].group, mid[i].pno, mid[i].flag,
                   mid[i].op, mid[i].interval, mid[i].hres, mid[i].vres,
                   mid[i].dispatch);

        restore_entries(delivery, delivery_local, vpid, snap, nsnap, 1);

        na2 = read_regs(vpid, after, REG_MAX);
        printf("regtest: %d entries after restore\n", na2);
        for (i = 0; i < na2; i++)
            printf("  [%2d] group 0x%08x pno 0x%04x f%u o%u iv %u %ux%u"
                   " d%u\n", i, after[i].group, after[i].pno,
                   after[i].flag, after[i].op, after[i].interval,
                   after[i].hres, after[i].vres, after[i].dispatch);

        i2 = diff_regs(snap, nsnap, after, na2);
        printf("regtest: %d field difference(s) vs snapshot\n", i2);
        return i2 == 0 ? 0 : 7;
    }

    /* ---- native listener takeover ---- */
    if (takeover) {
        reg_ent cur[REG_MAX];
        unsigned short done[REG_MAX];
        int ndone = 0, nc;

        if (!delivery) {
            printf("takeover: DeliveryEntry unavailable; leaving the"
                   " native listeners alone\n");
            exit_code = 6;
            goto cleanup;
        }
        vpid = find_vehicle_pid();
        if (vpid <= 0) {
            printf("takeover: cannot locate vehicle.exe; aborting\n");
            exit_code = 6;
            goto cleanup;
        }
        nsnap = read_regs(vpid, snap, REG_MAX);
        if (nsnap <= 0) {
            printf("takeover: cannot read listener table of pid %d\n", vpid);
            exit_code = 6;
            goto cleanup;
        }
        printf("takeover: vehicle.exe pid %d, %d listener entries\n",
               vpid, nsnap);
        for (i = 0; i < nsnap; i++)
            printf("  [%2d] group 0x%08x pno 0x%04x iv %u %ux%u"
                   " flag %u op %u\n",
                   i, snap[i].group, snap[i].pno, snap[i].interval,
                   snap[i].hres, snap[i].vres, snap[i].flag, snap[i].op);
        if (snap_write(vpid, snap, nsnap) != 0)
            printf("takeover: WARNING cannot write %s\n", SNAP_PATH);
        else
            printf("takeover: snapshot written to %s\n", SNAP_PATH);
        have_snap = 1;

        for (i = 0; i < nsnap; i++) {
            int j;
            if (snap[i].group != CMD_TOUCH || snap[i].pno == want) continue;
            for (j = 0; j < ndone; j++)
                if (done[j] == snap[i].pno) break;
            if (j < ndone) continue;
            done[ndone++] = snap[i].pno;
            if (sigsetjmp(jb, 1)) {
                printf("takeover: fault while unregistering\n");
                break;
            }
            r = delivery(snap[i].pno, CMD_TOUCH, 2, 1, 0, 0, 0);
            printf("takeover: unregister 0x%04x -> %d\n", snap[i].pno, r);
            if (r == 0)
                for (j = 0; j < nsnap; j++)
                    if (snap[j].pno == snap[i].pno &&
                        snap[j].group == CMD_TOUCH)
                        snap[j].removed = 1;
        }

        nc = read_regs(vpid, cur, REG_MAX);
        if (nc >= 0) {
            int left = 0;
            for (i = 0; i < nc; i++)
                if (cur[i].group == CMD_TOUCH && cur[i].pno != want) left++;
            printf("takeover: %d native touch listener(s) left\n", left);
        }
        printf("takeover: native UI touch is OFF until this exits\n");
    }

    /* ---- register exactly once ---- */
    if (sigsetjmp(jb, 1)) { printf("fault during register\n"); exit_code = 4; goto cleanup; }
    rc = reg(want, 100, 800, 480);
    printf("register(0x%04x, 100, 800, 480) -> %d\n", want, rc);
    if (rc != 0) {
        if (rc == -5)
            printf("STOP: -5 = vehicle.exe registration table full;"
                   " not looping, not restarting vehicle.exe\n");
        else if (rc == -4)
            printf("STOP: -4 = bad arguments\n");
        else
            printf("STOP: unexpected reply 0x%08x\n", (unsigned)rc);
        exit_code = 5;
        goto cleanup;
    }
    registered = 1;

    /* ---- screen window ---- */
    errno = 0;
    if (screen_create_context(&ctx, SCREEN_APPLICATION_CONTEXT) != 0) {
        printf("screen_create_context failed errno=%d\n", errno);
    } else {
        int dcount = 0;
        int size[2] = {SCR_W, SCR_H};
        int pos[2] = {0, 0};
        int fmt = SCREEN_FORMAT_RGBA8888;
        int usage = SCREEN_USAGE_WRITE | SCREEN_USAGE_NATIVE;
        int vis = 1;

        screen_get_context_property_iv(ctx, SCREEN_PROPERTY_DISPLAY_COUNT,
                                        &dcount);
        screen_get_context_property_pv(ctx, SCREEN_PROPERTY_DISPLAYS,
                                        (void **)&disp);

        if (screen_create_window(&win, ctx) != 0) {
            printf("screen_create_window failed errno=%d\n", errno);
        } else {
            screen_set_window_property_iv(win, SCREEN_PROPERTY_SIZE, size);
            screen_set_window_property_iv(win, SCREEN_PROPERTY_POSITION, pos);
            screen_set_window_property_iv(win, SCREEN_PROPERTY_FORMAT, &fmt);
            screen_set_window_property_iv(win, SCREEN_PROPERTY_USAGE, &usage);
            rc = screen_set_window_property_iv(win, SCREEN_PROPERTY_ZORDER,
                                                &zorder);
            printf("zorder %d -> rc=%d errno=%d\n", zorder, rc, errno);
            if (disp)
                screen_set_window_property_pv(win, SCREEN_PROPERTY_DISPLAY,
                                               (void **)&disp);
            errno = 0;
            rc = screen_create_window_buffers(win, nbuf);
            printf("create_window_buffers(%d) rc=%d errno=%d\n",
                   nbuf, rc, errno);
            if (rc == 0) {
                screen_get_window_property_pv(win, SCREEN_PROPERTY_RENDER_BUFFERS,
                                               (void **)bufs);
                screen_set_window_property_iv(win, SCREEN_PROPERTY_VISIBLE,
                                               &vis);
                screen_ok = 1;
                for (i = 0; i < nbuf; i++)
                    if (!bufs[i]) nbuf = i;
                printf("screen ready: %d buffers\n", nbuf);
            }
        }
    }
    if (!screen_ok) printf("continuing without rendering\n");

    printf("registered; overlay for %d s\n", secs);

    g_t0 = ms();
    g_rate_t = g_t0;
    last_render = 0;

    while (!stop_flag && (ms() - g_t0) < (long)secs * 1000L) {
        /* drain everything that is queued */
        for (k = 0; k < 64; k++) {
            if (sigsetjmp(jb, 1)) { fault_flag = 1; break; }
            r = rcv(pno, RCV_SIZE, buf, 1);
            g_lastrc = r;
            if (r != 1) break;

            {
                unsigned short cmd = *(unsigned short *)(buf + 0x08);
                unsigned short len = *(unsigned short *)(buf + 0x0a);
                const unsigned char *p = buf + 0x10;

                if (cmd != MSG_TOUCH) {
                    g_nbad++;
                    printf("unexpected cmd 0x%04x len 0x%04x src 0x%04x\n",
                           cmd, len, *(unsigned short *)(buf + 0x04));
                    continue;
                }
                if (len < 0x10) {
                    g_nbad++;
                    printf("short 0x210 len 0x%04x\n", len);
                    continue;
                }

                memcpy(g_pay, p, 16);
                g_state = p[4];
                g_x = p[8] | (p[9] << 8);
                g_y = p[10] | (p[11] << 8);
                if (g_x >= SCR_W) g_x = SCR_W - 1;
                if (g_y >= SCR_H) g_y = SCR_H - 1;
                g_have = 1;
                g_nmsg++;

                if (g_x < g_minx) g_minx = g_x;
                if (g_y < g_miny) g_miny = g_y;
                if (g_x > g_maxx) g_maxx = g_x;
                if (g_y > g_maxy) g_maxy = g_y;

                tr_x[tr_head] = g_x;
                tr_y[tr_head] = g_y;
                tr_s[tr_head] = g_state;
                tr_head = (tr_head + 1) % TRAIL;
                if (tr_n < TRAIL) tr_n++;

                g_rate_cnt++;
                dirty = 1;

                if (!quiet)
                    printf("[%5ld ms] %-7s X=%3d Y=%3d  pay=%02x%02x%02x"
                           "%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x"
                           "%02x%02x\n",
                           ms() - g_t0, state_name(g_state), g_x, g_y,
                           g_pay[0], g_pay[1], g_pay[2], g_pay[3],
                           g_pay[4], g_pay[5], g_pay[6], g_pay[7],
                           g_pay[8], g_pay[9], g_pay[10], g_pay[11],
                           g_pay[12], g_pay[13], g_pay[14], g_pay[15]);
            }
        }
        if (fault_flag) { printf("fault in receive loop\n"); break; }

        now = ms();
        if (now - g_rate_t >= 1000) {
            g_rate = g_rate_cnt;
            g_rate_cnt = 0;
            g_rate_t = now;
            dirty = 1;
        }

        if (screen_ok && (dirty || now - last_render >= 250)) {
            void *ptr = 0;
            int stride = 0;
            int rect4[4] = {0, 0, SCR_W, SCR_H};

            screen_get_buffer_property_pv(bufs[cur], SCREEN_PROPERTY_POINTER,
                                           &ptr);
            screen_get_buffer_property_iv(bufs[cur], SCREEN_PROPERTY_STRIDE,
                                           &stride);
            if (ptr && stride >= SCR_W * 4) {
                g_fb = (unsigned char *)ptr;
                g_stride = stride;
                render(pno);
                screen_post_window(win, bufs[cur], 1, rect4, 0);
                cur = (cur + 1) % nbuf;
            }
            last_render = now;
            dirty = 0;
        }

        usleep(POLL_US);
    }

    if (stop_flag) printf("signal received; shutting down\n");
    else           printf("timeout reached; shutting down\n");

cleanup:
    if (registered && unreg) {
        if (sigsetjmp(jb, 1)) {
            printf("fault during unregister\n");
        } else {
            unreg(want);
            printf("unregistered 0x%04x\n", want);
        }
    }

    if (have_snap && delivery && vpid > 0)
        restore_entries(delivery, delivery_local, vpid, snap, nsnap, 1);

    printf("total 0x210=%d unexpected=%d\n", g_nmsg, g_nbad);

    if (fault_flag) {
        printf("faulted; skipping screen teardown\n");
        _exit(9);
    }
    if (win) screen_destroy_window(win);
    if (ctx) screen_destroy_context(ctx);
    printf("done\n");
    return exit_code;
}