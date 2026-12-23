/* Touch Diag: fullscreen live touch diagnostic for the 13.5CY panel.
 *
 * usage: touch_diag [seconds] [pno] [zorder] [options]
 *
 *   seconds  bounded run time, default 120
 *   pno      ACUA node number, default 0x7f02
 *   zorder   Screen z-order, default 2000000 (above aa-app's 1000000)
 *
 * options
 *
 *   -t, --takeover   snapshot every native touch listener out of
 *                    vehicle.exe's table and unregister it, so the
 *                    stock UI stops reacting to the panel.  Everything
 *                    removed is re-registered on exit.  THIS IS THE
 *                    DEFAULT.
 *   -N, --no-takeover  leave the native listeners alone; overlay only.
 *   -r, --restore    do not run: read /tmp/touch_regs.bak and put back
 *                    any touch listener that is missing from the live
 *                    table.  Use this after a crash or SIGKILL.
 *   -T, --regtest    do not run: snapshot, unregister, restore, then
 *                    diff the table against the snapshot.  Proves the
 *                    restore path without running the overlay.
 *   --only <pno>     with --regtest, restrict the unregister step to
 *                    one node.
 *   -v, --verbose    print every PRESS/MOVE/RELEASE line (off by
 *                    default).
 *   -q, --quiet      force the per-message line off.
 *   -n, --no-screen  headless: no window, no buffers, no rendering.
 *   -b, --block      blocking receive + 250 ms tick instead of
 *                    polling.
 *   --poll <us>      poll interval in microseconds, default 5000.
 *   -h, --help       print this screen.
 *
 * exit gesture: tap the far left edge, then the far right, alternating,
 * six times inside 2 s (L R L R L R).  Any other tap restarts the
 * count.  Ctrl-C / SIGTERM also stop it.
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
 *   4. Receive _sys_RcvMsg(pno, 0x410, buf, ...) on the SAME thread
 *      that was registered, repaint on change and once a second when
 *      idle, for at most `seconds`.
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
 * Performance notes, measured on the unit:
 *
 *   - The background fill is 1.5 MB a frame and memory bound.  A NEON
 *     vst1.32 fill is ~28% faster than a 32-bit word store (3.0 ms vs
 *     4.2 ms), so the build needs -mfpu=neon -mfloat-abi=softfp.
 *   - The translucent panel must NOT be blended in place: the
 *     framebuffer is uncached, so 64k read-modify-write pixels cost
 *     ~42 ms a frame.  It is blended once into a private buffer and
 *     memcpy()ed, which costs ~0.9 ms.
 *   - screen_fill() does not clear the buffer on this unit, so it is
 *     not usable for the background.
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
#include <sys/time.h>
#include <errno.h>
#include <fcntl.h>
#include <dirent.h>

#include <screen/screen.h>

#include "acua_gotfix.h"

#define OFF_GETPNO  0x6a584u   /* _sys_GetPno st_value (file offset) */

#define CMD_TOUCH   0x80000040u
#define CMD_KEY     0x80000041u   /* "Key" group: the physical buttons */
#define MSG_TOUCH   0x210
#define MSG_KEY     0x211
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

/* Periodic wake-up for --block: the only job is to interrupt the
 * blocking receive so the main loop can repaint and check its
 * deadline.  No work is done in the handler itself. */
static volatile sig_atomic_t g_tick;

static void on_tick(int sig)
{
    (void)sig;
    g_tick++;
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

/* Solid fill.  The background is 384000 pixels, so this is the hot
 * path: clip once, build the 32-bit pixel word once, then walk each
 * row with a plain word store instead of calling px() per pixel. */
static void rect(int x0, int y0, int w, int h,
                 unsigned r, unsigned g, unsigned b)
{
    unsigned char *row;
    unsigned word;
    int x, y, x1, y1;

    if (w <= 0 || h <= 0) return;
    x1 = x0 + w;
    y1 = y0 + h;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > SCR_W) x1 = SCR_W;
    if (y1 > SCR_H) y1 = SCR_H;
    if (x0 >= x1 || y0 >= y1) return;

    /* memory order is B, G, R, A */
    word = (b & 0xff) | ((g & 0xff) << 8) | ((r & 0xff) << 16) |
           0xff000000u;

    if ((g_stride & 3) == 0) {
        for (y = y0; y < y1; y++) {
            unsigned *p = (unsigned *)(g_fb + (size_t)y * g_stride +
                                       (size_t)x0 * 4);
            for (x = x0; x < x1; x++) *p++ = word;
        }
        return;
    }
    for (y = y0; y < y1; y++) {
        row = g_fb + (size_t)y * g_stride;
        for (x = x0; x < x1; x++) {
            unsigned char *p = row + (size_t)x * 4;
            p[0] = (unsigned char)b;
            p[1] = (unsigned char)g;
            p[2] = (unsigned char)r;
            p[3] = 0xff;
        }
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

static int text_w(int sc, const char *s)
{
    int n = 0;
    while (*s++) n++;
    return n * 6 * sc;
}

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

/* ---- exit gesture ---------------------------------------------------
 *
 * Six alternating edge taps inside two seconds: L R L R L R.  A tap is
 * "edge" when it lands in the outer 80 px of either side.  Any tap that
 * is not the expected next edge (including a centre tap) restarts the
 * count, so ordinary use cannot trip it by accident. */
#define EDGE_W   80
#define GX_TAPS  6
#define GX_MS    2000

static int  gx_n;       /* accepted taps so far */
static int  gx_next;    /* 0 = expect left, 1 = expect right */
static long gx_t0;      /* time of the first accepted tap */
static int  gx_fired;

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

/* ---- physical buttons ------------------------------------------------
 *
 * The nine buttons around the screen arrive on ACUA group 0x80000041
 * ("Key"), command 0x211, as a 64-bit little-endian bitmask at payload
 * offset 4.  A press sets one bit; the release is the same message with
 * an all-zero mask.  The bits were mapped by pressing each control in
 * turn against key_probe:
 *
 *    8 SEEK UP     9 PHONE      10 AUDIO     11 EJECT
 *   22 VOL KNOB   23 TRACK DOWN 31 TUNE KNOB 35 HOME   36 APPS
 *
 * Key listeners cannot be unregistered: vehicle.exe's op-2 handler
 * only removes group 0x80000040 entries and answers 0xfffffffc for
 * anything else.  The entry therefore outlives this process, so
 * registration is idempotent -- the live table is checked first and an
 * existing (pno, group) entry is reused instead of appended.
 *
 * Knob *rotation* is not in the ACUA stream at all.  vehicle.exe only
 * ever broadcasts groups 0x40/0x41/0x42, and rotation is routed
 * point-to-point, so only presses are visible here.
 */

#define KEY_BITS 64

static int  g_nkey;
static int  g_key_bit = -1;
static int  g_key_down;
static char g_key_name[24] = "---";

static const char *key_name(int bit)
{
    switch (bit) {
    case 8:  return "SEEK UP";
    case 9:  return "PHONE";
    case 10: return "AUDIO";
    case 11: return "EJECT";
    case 22: return "VOL KNOB";
    case 23: return "TRACK DOWN";
    case 31: return "TUNE KNOB";
    case 35: return "HOME";
    case 36: return "APPS";
    default: return 0;
    }
}

/* Decode one 0x211.  Returns 1 if it was a usable key message. */
static int handle_key(const unsigned char *buf, int quiet)
{
    unsigned short cmd = *(const unsigned short *)(buf + 0x08);
    unsigned short len = *(const unsigned short *)(buf + 0x0a);
    const unsigned char *p = buf + 0x10;
    unsigned long long mask = 0;
    const char *nm;
    int bit, j;

    if (cmd != MSG_KEY) return 0;
    if (len < 12) {
        g_nbad++;
        printf("short 0x211 len 0x%04x\n", len);
        return 0;
    }

    for (j = 0; j < 8; j++)
        mask |= (unsigned long long)p[4 + j] << (8 * j);

    g_nkey++;

    if (!mask) {
        g_key_down = 0;
        if (!quiet)
            printf("[%5ld ms] KEY  release\n", ms() - g_t0);
        return 1;
    }

    for (bit = 0; bit < KEY_BITS; bit++)
        if (mask & (1ULL << bit)) break;

    if (bit < KEY_BITS) {
        nm = key_name(bit);
        if (nm) {
            strncpy(g_key_name, nm, sizeof(g_key_name) - 1);
            g_key_name[sizeof(g_key_name) - 1] = 0;
        } else {
            sprintf(g_key_name, "BIT %d", bit);
        }
        g_key_bit = bit;
        g_key_down = 1;
    }

    if (!quiet)
        printf("[%5ld ms] KEY  %-10s bit %2d mask %016llx\n",
               ms() - g_t0, g_key_name, bit, mask);
    return 1;
}

/* ---- render --------------------------------------------------------- */

#define PANEL_W 384
#define PANEL_H 168
#define PANEL_X (SCR_W - PANEL_W - 8)          /* 408 */
#define PANEL_Y (SCR_H - 26 - 8 - PANEL_H)     /* 278 */
#define PANEL_A 150            /* panel opacity, 0..255 */

/* Text lines inside the panel, relative to PANEL_X/PANEL_Y. */
#define PL_XY_Y    34
#define PL_XY_H    21
#define PL_ST_Y    66
#define PL_ST_H    21
#define PL_MSG_Y   100
#define PL_PAY1_Y  114
#define PL_PAY2_Y  126
#define PL_MM_Y    142
#define PL_KEY_Y   152
#define PL_SMALL_H 7

/* Text for one frame, formatted once and then drawn. */
typedef struct {
    char xy[40], st[16], msg[48], pay1[64], pay2[64], mm[48], key[40];
    char lab[24], bar[96];
    int  lab_x, lab_y;
} frame_txt;

static frame_txt ft;

static void render_prepare(unsigned short pno)
{
    long up = ms() - g_t0;
    int lx = g_x + 34, ly = g_y - 34;

    if (lx > SCR_W - 120) lx = g_x - 34 - 120;
    if (ly < 4) ly = 4;
    if (ly > SCR_H - 20) ly = SCR_H - 20;
    ft.lab_x = lx;
    ft.lab_y = ly;
    sprintf(ft.lab, "%d,%d", g_x, g_y);

    if (g_have) {
        sprintf(ft.xy, "X %d  Y %d", g_x, g_y);
        strcpy(ft.st, state_name(g_state));
    } else {
        strcpy(ft.xy, "X ---  Y ---");
        strcpy(ft.st, "WAITING");
    }

    sprintf(ft.msg, "MSG %d  BAD %d  RC %d", g_nmsg, g_nbad, g_lastrc);

    if (g_have) {
        sprintf(ft.pay1, "PAY %02X %02X %02X %02X %02X %02X %02X %02X",
                g_pay[0], g_pay[1], g_pay[2], g_pay[3],
                g_pay[4], g_pay[5], g_pay[6], g_pay[7]);
        sprintf(ft.pay2, "    %02X %02X %02X %02X %02X %02X %02X %02X",
                g_pay[8], g_pay[9], g_pay[10], g_pay[11],
                g_pay[12], g_pay[13], g_pay[14], g_pay[15]);
    } else {
        strcpy(ft.pay1, "PAY (NO 0X210 YET)");
        ft.pay2[0] = 0;
    }

    if (g_maxx >= 0)
        sprintf(ft.mm, "MIN %d,%d  MAX %d,%d",
                g_minx, g_miny, g_maxx, g_maxy);
    else
        ft.mm[0] = 0;

    if (g_key_bit >= 0)
        sprintf(ft.key, "KEY %s%s  %d", g_key_name,
                g_key_down ? " DOWN" : "", g_nkey);
    else
        sprintf(ft.key, "KEY ---  %d", g_nkey);

    sprintf(ft.bar, "PNO %04X  %d MSG/S  RC %d  UP %ldS",
            pno, g_rate, g_lastrc, up / 1000);
}

/* ---- background fill ------------------------------------------------
 *
 * The background is 800x480x4 = 1.5 MB and is rewritten every frame.
 * A 128-bit NEON store is about 28% faster than a 32-bit word store
 * here, and the fill is memory bound, so this is as fast as it gets
 * without asking the driver to clear the buffer for us (screen_fill()
 * does not clear on this unit). */

#include <arm_neon.h>

static void fill_neon(int x0, int y0, int w, int h,
                      unsigned r, unsigned g, unsigned b)
{
    unsigned word = (b & 0xff) | ((g & 0xff) << 8) | ((r & 0xff) << 16) |
                    0xff000000u;
    uint32x4_t v = vdupq_n_u32(word);
    int x, y;

    for (y = y0; y < y0 + h; y++) {
        unsigned *p = (unsigned *)(g_fb + (size_t)y * g_stride +
                                   (size_t)x0 * 4);
        int n = w;
        for (x = 0; x + 8 <= n; x += 8) {
            vst1q_u32(p, v);
            vst1q_u32(p + 4, v);
            p += 8;
        }
        for (; x + 4 <= n; x += 4) {
            vst1q_u32(p, v);
            p += 4;
        }
        for (; x < n; x++) *p++ = word;
    }
}

/* The panel is translucent, and blending it in place costs about 42 ms
 * a frame because the framebuffer is uncached and every destination
 * read is a slow bus transaction.  What sits under the panel never
 * changes (background plus grid), so blend it once into a private
 * buffer and memcpy that each frame instead.  The trail, crosshair and
 * marker are then drawn on top of the panel, which keeps them visible
 * and costs a few hundred pixels. */
static unsigned char panel_buf[PANEL_W * PANEL_H * 4];
static int panel_ready;

static void panel_init(void)
{
    int x, y;

    for (y = 0; y < PANEL_H; y++) {
        for (x = 0; x < PANEL_W; x++) {
            int sx = PANEL_X + x, sy = PANEL_Y + y;
            unsigned br = 10, bg = 12, bb = 18;
            unsigned char *p = panel_buf + ((size_t)y * PANEL_W + x) * 4;
            int edge;

            /* grid lines under the panel */
            if (sx % 100 == 0 || sy % 100 == 0) {
                br = 26; bg = 30; bb = 40;
            }
            /* panel body, then its 2 px border */
            edge = (x < 2 || x >= PANEL_W - 2 ||
                    y < 2 || y >= PANEL_H - 2);
            if (edge) {
                br = (70 * 220 + br * 35) / 255;
                bg = (82 * 220 + bg * 35) / 255;
                bb = (104 * 220 + bb * 35) / 255;
            } else {
                br = (20 * PANEL_A + br * (255 - PANEL_A)) / 255;
                bg = (23 * PANEL_A + bg * (255 - PANEL_A)) / 255;
                bb = (30 * PANEL_A + bb * (255 - PANEL_A)) / 255;
            }
            p[0] = (unsigned char)bb;
            p[1] = (unsigned char)bg;
            p[2] = (unsigned char)br;
            p[3] = 0xff;
        }
    }
    panel_ready = 1;
}

static void panel_blit(void)
{
    int y;

    if (!panel_ready) panel_init();
    for (y = 0; y < PANEL_H; y++)
        memcpy(g_fb + (size_t)(PANEL_Y + y) * g_stride +
               (size_t)PANEL_X * 4,
               panel_buf + (size_t)y * PANEL_W * 4,
               (size_t)PANEL_W * 4);
}

/* Clear the whole panel to the background colour. */
static void render_bg(void)
{
    fill_neon(0, 0, SCR_W, SCR_H, 10, 12, 18);
}

/* Everything except the background. */
static void render_rest(unsigned short pno)
{
    unsigned r, g, b;
    int i, x, y;

    state_colour(g_state, &r, &g, &b);

    /* grid */
    for (x = 100; x < SCR_W; x += 100)
        rect(x, 0, 1, SCR_H, 26, 30, 40);
    for (y = 100; y < SCR_H; y += 100)
        rect(0, y, SCR_W, 1, 26, 30, 40);

    /* translucent panel background, precomputed once */
    panel_blit();

    /* trail */
    for (i = 0; i < tr_n; i++) {
        int k = (tr_head - 1 - i + TRAIL * 2) % TRAIL;
        unsigned t = (unsigned)(220 - i * 4);
        unsigned cr, cg, cb;
        state_colour(tr_s[k], &cr, &cg, &cb);
        if (t < 40) t = 40;
        rect(tr_x[k] - 2, tr_y[k] - 2, 5, 5,
             cr * t / 255, cg * t / 255, cb * t / 255);
    }

    /* crosshair */
    rect(g_x, 0, 1, SCR_H, r, g, b);
    rect(0, g_y, SCR_W, 1, r, g, b);

    /* marker */
    circle(g_x, g_y, 26, r, g, b);
    circle(g_x, g_y, 27, r, g, b);
    if (g_state == 2)
        disc(g_x, g_y, 9, r, g, b);
    else
        disc(g_x, g_y, 5, r, g, b);


    /* coordinate label next to the marker, kept on screen */
    text(ft.lab_x, ft.lab_y, 2, ft.lab, 255, 255, 255);

    /* ---- info panel text, drawn over the panel background ---- */
    text(PANEL_X + 10, PANEL_Y + 8, 2, "TOUCH DIAG", 230, 236, 245);
    {
        char pb[16];
        sprintf(pb, "PNO %04X", pno);
        text(PANEL_X + 222, PANEL_Y + 11, 1, pb, 140, 150, 168);
    }

    text(PANEL_X + 10, PANEL_Y + PL_XY_Y, 3, ft.xy, 255, 255, 255);
    text(PANEL_X + 10, PANEL_Y + PL_ST_Y, 3, ft.st, r, g, b);
    text(PANEL_X + 10, PANEL_Y + PL_MSG_Y, 1, ft.msg, 170, 180, 200);
    text(PANEL_X + 10, PANEL_Y + PL_PAY1_Y, 1, ft.pay1, 150, 200, 150);
    if (ft.pay2[0])
        text(PANEL_X + 10, PANEL_Y + PL_PAY2_Y, 1, ft.pay2, 150, 200, 150);
    if (ft.mm[0])
        text(PANEL_X + 10, PANEL_Y + PL_MM_Y, 1, ft.mm, 140, 150, 168);

    /* last physical button; amber while it is held down */
    text(PANEL_X + 10, PANEL_Y + PL_KEY_Y, 1, ft.key,
         g_key_down ? 255 : 140, g_key_down ? 200 : 150,
         g_key_down ? 90 : 168);

    /* ---- bottom bar ---- */
    rect(0, SCR_H - 26, SCR_W, 26, 20, 23, 30);
    rect(0, SCR_H - 26, 1, 26, 70, 82, 104);
    text(10, SCR_H - 20, 1, ft.bar, 170, 180, 200);

    /* exit gesture: progress once started, hint otherwise */
    if (gx_n > 0) {
        char gb[24];
        sprintf(gb, "EXIT %d/6", gx_n);
        text(330, SCR_H - 20, 1, gb, 255, 210, 120);
    } else {
        text(330, SCR_H - 20, 1, "EXIT L R L R L R", 120, 130, 150);
    }

    /* credit, right justified */
    {
        const char *cr = "BROUGHT TO YOU BY COLTB45";
        text(SCR_W - 10 - text_w(1, cr), SCR_H - 20, 1, cr, 150, 200, 150);
    }
}

/* Format the frame text, paint the whole scene, and count the frame. */
static void render(unsigned short pno)
{
    render_prepare(pno);
    render_bg();
    render_rest(pno);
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

/* Is (pno, group 0x41) already in the live listener table?  Key
 * entries cannot be removed, so a previous run leaves one behind and
 * registering again would only append a duplicate. */
static int key_entry_present(int pid, unsigned short pno)
{
    reg_ent e[REG_MAX];
    int n = read_regs(pid, e, REG_MAX), i;

    for (i = 0; i < n; i++)
        if (e[i].group == CMD_KEY && e[i].pno == pno) return 1;
    return 0;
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

/* Decode one received message.  Returns 1 if it was a usable 0x210,
 * 0 otherwise.  Kept out of the receive loop so the blocking and
 * polling paths share exactly one decoder. */
static int handle_msg(const unsigned char *buf, int quiet)
{
    unsigned short cmd = *(const unsigned short *)(buf + 0x08);
    unsigned short len = *(const unsigned short *)(buf + 0x0a);
    const unsigned char *p = buf + 0x10;

    if (cmd != MSG_TOUCH) {
        g_nbad++;
        printf("unexpected cmd 0x%04x len 0x%04x src 0x%04x\n",
               cmd, len, *(const unsigned short *)(buf + 0x04));
        return 0;
    }
    if (len < 0x10) {
        g_nbad++;
        printf("short 0x210 len 0x%04x\n", len);
        return 0;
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

    /* exit gesture: only a press starts a tap */
    if (g_state == 2) {
        long t = ms();
        int side = g_x < EDGE_W ? 0
                 : (g_x > SCR_W - 1 - EDGE_W ? 1 : -1);

        if (side < 0 || (gx_n > 0 && t - gx_t0 > GX_MS))
            gx_n = 0;

        if (side >= 0) {
            if (gx_n == 0) {
                gx_n = 1;
                gx_next = 1;
                gx_t0 = t;
            } else if (side == gx_next) {
                gx_n++;
                gx_next ^= 1;
            } else {
                gx_n = 0;
            }
        }

        if (gx_n >= GX_TAPS && !gx_fired) {
            gx_fired = 1;
            stop_flag = 1;
            printf("exit gesture: %d alternating edge taps\n", gx_n);
        }
    }

    if (!quiet)
        printf("[%5ld ms] %-7s X=%3d Y=%3d  pay=%02x%02x%02x"
               "%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x"
               "%02x%02x\n",
               ms() - g_t0, state_name(g_state), g_x, g_y,
               g_pay[0], g_pay[1], g_pay[2], g_pay[3],
               g_pay[4], g_pay[5], g_pay[6], g_pay[7],
               g_pay[8], g_pay[9], g_pay[10], g_pay[11],
               g_pay[12], g_pay[13], g_pay[14], g_pay[15]);
    return 1;
}

/* Route one received message to the right decoder.  Returns 1 if it
 * changed something worth repainting. */
static int dispatch_msg(const unsigned char *buf, int quiet)
{
    unsigned short cmd = *(const unsigned short *)(buf + 0x08);

    if (cmd == MSG_KEY) return handle_key(buf, quiet);
    return handle_msg(buf, quiet);
}

/* ---- main ----------------------------------------------------------- */

static void usage(const char *prog)
{
    printf(
"Touch Diag - live touch diagnostic and native-UI takeover for the 13.5CY\n"
"\n"
"usage: %s [seconds] [pno] [zorder] [options]\n"
"\n"
"positional\n"
"  seconds            run time in seconds, 1..3600 (default 120)\n"
"  pno                ACUA node number (default 0x7f02)\n"
"  zorder             screen z-order (default 2000000)\n"
"\n"
"options\n"
"  -t, --takeover     snapshot the native touch listeners out of\n"
"                     vehicle.exe and unregister them, so the stock UI\n"
"                     stops reacting to the panel.  Restored on exit.\n"
"                     This is the DEFAULT.\n"
"  -N, --no-takeover  leave the native listeners alone (overlay only).\n"
"  -r, --restore      do not run: put back anything missing from the\n"
"                     live table using /tmp/touch_regs.bak.\n"
"  -T, --regtest      do not run: snapshot, unregister, restore, then\n"
"                     diff the table.  Proves the restore path.\n"
"      --only <pno>   with --regtest, restrict unregister to one node.\n"
"  -v, --verbose      print every PRESS/MOVE/RELEASE and KEY line\n"
"                     (default off).\n"
"  -k, --no-keys      do not listen for the physical buttons.\n"
"  -q, --quiet        force the per-message line off.\n"
"  -n, --no-screen    headless: no window, no buffers, no rendering.\n"
"  -b, --block        blocking receive + 250 ms tick instead of polling.\n"
"      --poll <us>    poll interval in microseconds (default 5000).\n"
"  -h, --help         this screen.\n"
"\n"
"physical buttons\n"
"  The nine buttons around the screen are listened for on ACUA group\n"
"  0x80000041 (cmd 0x211) and shown on the panel as KEY <NAME>.\n"
"  SEEK UP, PHONE, AUDIO, EJECT, VOL KNOB, TRACK DOWN, TUNE KNOB,\n"
"  HOME, APPS.  Knob rotation is not broadcast on ACUA and is not\n"
"  visible.  Key listeners cannot be unregistered, so the entry is\n"
"  left in place and reused on the next run.\n"
"\n"
"exit gesture\n"
"  Tap the far left edge, then the far right, alternating, six times\n"
"  within 2 s: L R L R L R.  Any other tap restarts the count.\n"
"  Ctrl-C / SIGTERM also stop it.\n",
        prog);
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
    int nbuf = 2, cur = 0, screen_ok = 0;
    int zorder;

    int takeover = 1, restore_only = 0, quiet = 1, regtest = 0;
    int no_screen = 0, block = 0, poll_us = POLL_US;
    int no_keys = 0, keys_on = 0;
    unsigned only_pno = 0;
    int ai[3], nai = 0;
    int vpid = 0;
    reg_ent snap[REG_MAX];
    int nsnap = 0, have_snap = 0;
    int exit_code = 0;

    setvbuf(stdout, NULL, _IOLBF, 0);

    for (i = 1; i < argc; i++) {
        if (argv[i][0] == '-') {
            if (!strcmp(argv[i], "-h") || !strcmp(argv[i], "--help")) {
                usage(argv[0]);
                return 0;
            }
            else if (!strcmp(argv[i], "-t") || !strcmp(argv[i], "--takeover"))
                takeover = 1;
            else if (!strcmp(argv[i], "-N") ||
                     !strcmp(argv[i], "--no-takeover"))
                takeover = 0;
            else if (!strcmp(argv[i], "-r") || !strcmp(argv[i], "--restore"))
                restore_only = 1;
            else if (!strcmp(argv[i], "-v") || !strcmp(argv[i], "--verbose"))
                quiet = 0;
            else if (!strcmp(argv[i], "-q") || !strcmp(argv[i], "--quiet"))
                quiet = 1;
            else if (!strcmp(argv[i], "-T") || !strcmp(argv[i], "--regtest"))
                regtest = 1;
            else if (!strcmp(argv[i], "-k") || !strcmp(argv[i], "--no-keys"))
                no_keys = 1;
            else if (!strcmp(argv[i], "-n") || !strcmp(argv[i], "--no-screen"))
                no_screen = 1;
            else if (!strcmp(argv[i], "-b") || !strcmp(argv[i], "--block"))
                block = 1;
            else if (!strcmp(argv[i], "--poll") && i + 1 < argc)
                poll_us = atoi(argv[++i]);
            else if (!strcmp(argv[i], "--only") && i + 1 < argc)
                only_pno = (unsigned)strtoul(argv[++i], 0, 0);
            else {
                printf("unknown option %s (try -h)\n", argv[i]);
                return 1;
            }
        } else if (nai < 3) {
            ai[nai++] = i;
        }
    }

    if (poll_us < 100)     poll_us = 100;
    if (poll_us > 1000000) poll_us = 1000000;

    secs = nai > 0 ? atoi(argv[ai[0]]) : 120;
    if (secs < 1)    secs = 1;
    if (secs > 3600) secs = 3600;
    want = nai > 1 ? (unsigned short)strtoul(argv[ai[1]], 0, 0) : DEFAULT_PNO;
    zorder = nai > 2 ? atoi(argv[ai[2]]) : 2000000;

    printf("Touch Diag: %d s, pno 0x%04x, zorder %d%s%s%s%s%s\n",
           secs, want, zorder, takeover ? ", takeover" : ", no-takeover",
           restore_only ? ", restore" : "", no_screen ? ", headless" : "",
           block ? ", block" : "", no_keys ? ", no-keys" : ", keys");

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

    if (block) {
        struct sigaction tk;
        memset(&tk, 0, sizeof(tk));
        tk.sa_handler = on_tick;
        sigemptyset(&tk.sa_mask);
        tk.sa_flags = 0;            /* let the signal break the receive */
        sigaction(SIGALRM, &tk, NULL);
    }

    /* ---- bootstrap ---- */
    if (!dlopen("/fs/sd0/libcpp.so.4", RTLD_NOW | RTLD_GLOBAL))
        printf("libcpp preload failed: %s\n", dlerror());
    H = dlopen("/fs/sd0/libacua.so", RTLD_NOW | RTLD_GLOBAL);
    if (!H) { printf("dlopen failed: %s\n", dlerror()); return 1; }

    base = (unsigned)dlsym(H, "_sys_GetPno") - OFF_GETPNO;
    {
        long gt0 = ms();
        acua_gotfix_apply(H, base);
        printf("GOT repair: %ld ms\n", ms() - gt0);
    }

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

    /* ---- key group: the physical buttons ----------------------------
     *
     * Appended, never unregistered: op 2 only removes group 0x40, so a
     * key entry lives until vehicle.exe restarts.  Check the live table
     * first and reuse an existing entry rather than adding a duplicate.
     * A failure here is not fatal -- touch keeps working without it. */
    if (no_keys) {
        printf("keys: disabled by --no-keys\n");
    } else if (!delivery) {
        printf("keys: DeliveryEntry unavailable; buttons disabled\n");
    } else {
        if (vpid <= 0) vpid = find_vehicle_pid();
        if (vpid <= 0) {
            printf("keys: cannot locate vehicle.exe; buttons disabled\n");
        } else if (key_entry_present(vpid, want)) {
            printf("keys: 0x%04x already on group 0x%08x; reusing\n",
                   want, CMD_KEY);
            keys_on = 1;
        } else if (sigsetjmp(jb, 1)) {
            printf("keys: fault during registration; buttons disabled\n");
        } else {
            r = delivery(want, CMD_KEY, 1, 1, 0, 0, 0);
            printf("keys: register 0x%04x -> %d\n", want, r);
            if (r == 0) {
                keys_on = 1;
            } else if ((unsigned)r == 0xfffffffc) {
                printf("keys: -4 = bad arguments; buttons disabled\n");
            } else if (r == -5) {
                printf("keys: -5 = listener table full; buttons disabled\n");
            } else {
                printf("keys: unexpected reply 0x%08x; buttons disabled\n",
                       (unsigned)r);
            }
        }
    }

    /* ---- screen window ---- */
    if (no_screen) {
        printf("headless: no screen window, no buffers\n");
    } else {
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
    }

    printf("registered; overlay for %d s\n", secs);

    /* ---- drain whatever is already queued --------------------------
     * The ACUA receive queue outlives the process, so an earlier run
     * (or key_probe) can leave messages behind.  Discard them before
     * the timed window so they are not mistaken for live input. */
    {
        int drained = 0;
        for (k = 0; k < 256; k++) {
            if (sigsetjmp(jb, 1)) break;
            if (rcv(pno, RCV_SIZE, buf, 1) != 1) break;
            drained++;
        }
        if (drained) printf("drained %d stale message(s)\n", drained);
    }

    g_t0 = ms();
    g_rate_t = g_t0;
    last_render = 0;

    if (block) {
        /* 250 ms tick: fast enough for a responsive repaint, slow
         * enough that an idle listener wakes four times a second. */
        struct itimerval it;
        it.it_interval.tv_sec = 0;
        it.it_interval.tv_usec = 250000;
        it.it_value = it.it_interval;
        setitimer(ITIMER_REAL, &it, NULL);
    }

    while (!stop_flag) {
        now = ms();
        if (now - g_t0 >= (long)secs * 1000L) break;

        /* One fault guard per iteration, not per message: sigsetjmp()
         * saves the signal mask, so calling it for every 0x210 costs
         * two extra syscalls each time. */
        if (sigsetjmp(jb, 1)) { fault_flag = 1; break; }

        if (block) {
            /* Blocking receive: the thread sleeps in the kernel until
             * a message arrives or the SIGALRM tick fires, so an idle
             * listener costs no CPU at all. */
            r = rcv(pno, RCV_SIZE, buf, 0);
            g_lastrc = r;
            if (r == 1) {
                if (dispatch_msg(buf, quiet)) dirty = 1;
            } else {
                /* interrupted by the tick, or a spurious empty */
                usleep(1000);
            }
        } else {
            /* drain everything that is queued */
            for (k = 0; k < 64; k++) {
                r = rcv(pno, RCV_SIZE, buf, 1);
                g_lastrc = r;
                if (r != 1) break;
                if (dispatch_msg(buf, quiet)) dirty = 1;
            }
        }
        if (fault_flag) { printf("fault in receive loop\n"); break; }

        if (now - g_rate_t >= 1000) {
            g_rate = g_rate_cnt;
            g_rate_cnt = 0;
            g_rate_t = now;
            dirty = 1;
        }

        /* Nothing on screen changes between touches except the elapsed
         * time and the 1 Hz rate counter, so a 1 s idle refresh is
         * enough; 250 ms used to repaint the whole panel four times a
         * second for no visible benefit. */
        if (screen_ok && (dirty || now - last_render >= 1000)) {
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

        /* In block mode the receive itself is the wait. */
        if (!block) usleep(poll_us);
    }

    if (gx_fired)      printf("exit gesture; shutting down\n");
    else if (stop_flag) printf("signal received; shutting down\n");
    else               printf("timeout reached; shutting down\n");


cleanup:
    if (registered && unreg) {
        if (sigsetjmp(jb, 1)) {
            printf("fault during unregister\n");
        } else {
            unreg(want);
            printf("unregistered 0x%04x\n", want);
        }
    }

    /* The key entry is deliberately left behind: vehicle.exe's op-2
     * handler only removes group 0x40 and answers 0xfffffffc for
     * anything else.  The next run reuses it via key_entry_present(). */
    if (keys_on)
        printf("keys: 0x%04x left on group 0x%08x (cannot unregister)\n",
               want, CMD_KEY);

    if (have_snap && delivery && vpid > 0)
        restore_entries(delivery, delivery_local, vpid, snap, nsnap, 1);

    printf("total 0x210=%d keys=%d unexpected=%d\n",
           g_nmsg, g_nkey, g_nbad);

    if (fault_flag) {
        printf("faulted; skipping screen teardown\n");
        _exit(9);
    }
    if (win) screen_destroy_window(win);
    if (ctx) screen_destroy_context(ctx);
    printf("done\n");
    return exit_code;
}