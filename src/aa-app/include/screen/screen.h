/*
 * Minimal QNX Screen (libscreen) header for the Panasonic 13.5CY.
 *
 * The QNX 6.5.0 SP1 sysroot shipped with our cross toolchain has no
 * <screen/screen.h>, but the target's /usr/lib/libscreen.so.1 exports the
 * full Screen API.  This header declares only the subset aa-app uses.
 *
 * The numeric constants below are the QNX Screen ABI values.  They are
 * validated at runtime by tools/screen_probe.c, which sets each property
 * and reads it back on the real head unit.
 */
#ifndef AA_SCREEN_H
#define AA_SCREEN_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef void *screen_context_t;
typedef void *screen_window_t;
typedef void *screen_buffer_t;
typedef void *screen_display_t;
typedef void *screen_pixmap_t;
typedef void *screen_event_t;
typedef void *screen_device_t;

/* Context / window types */
#define SCREEN_APPLICATION_CONTEXT 0
#define SCREEN_APPLICATION_WINDOW  0
#define SCREEN_CHILD_WINDOW        1

/*
 * Property ids.  Every value below was confirmed on the 13.5CY by
 * tools/screen_probe.c (set + read back) and tools/screen_shot.c.
 * Note that the window SIZE property is 40, not 39: id 39 is a
 * single-int property and reading it back yields only the width.
 */
#define SCREEN_PROPERTY_BUFFER_SIZE   5
#define SCREEN_PROPERTY_BUTTONS       6
#define SCREEN_PROPERTY_DEVICE        10
#define SCREEN_PROPERTY_FORMAT        14
#define SCREEN_PROPERTY_ID_STRING     20
#define SCREEN_PROPERTY_DISPLAY       11
#define SCREEN_PROPERTY_POINTER       34
#define SCREEN_PROPERTY_POSITION      35
#define SCREEN_PROPERTY_RENDER_BUFFERS 37
#define SCREEN_PROPERTY_SIZE          40
#define SCREEN_PROPERTY_SOURCE_SIZE   42
#define SCREEN_PROPERTY_GLOBAL_ALPHA  43
#define SCREEN_PROPERTY_STRIDE        44
#define SCREEN_PROPERTY_SWAP_INTERVAL 46
#define SCREEN_PROPERTY_USAGE         48
#define SCREEN_PROPERTY_VISIBLE       51
#define SCREEN_PROPERTY_ZORDER        54
#define SCREEN_PROPERTY_DISPLAY_COUNT 59
#define SCREEN_PROPERTY_DISPLAYS      60
#define SCREEN_PROPERTY_FLAGS         25
#define SCREEN_PROPERTY_MODIFIERS     26
#define SCREEN_PROPERTY_SCAN          27
#define SCREEN_PROPERTY_SYM           28
#define SCREEN_PROPERTY_SOURCE_POSITION 41
#define SCREEN_PROPERTY_TYPE          47
#define SCREEN_PROPERTY_TOUCH_ID      73
#define SCREEN_PROPERTY_TIMESTAMP     78
#define SCREEN_PROPERTY_SEQUENCE_ID   79
#define SCREEN_PROPERTY_FOCUS         84
#define SCREEN_PROPERTY_MTOUCH_FOCUS  85
#define SCREEN_PROPERTY_POINTER_FOCUS 86
#define SCREEN_PROPERTY_ID            87
#define SCREEN_PROPERTY_MOUSE_WHEEL   94

/* Event types */
#define SCREEN_EVENT_NONE            0
#define SCREEN_EVENT_POINTER         6
#define SCREEN_EVENT_KEYBOARD        7
#define SCREEN_EVENT_MTOUCH_PRETOUCH 99
#define SCREEN_EVENT_MTOUCH_TOUCH    100
#define SCREEN_EVENT_MTOUCH_MOVE     101
#define SCREEN_EVENT_MTOUCH_RELEASE  102

/* Pointer buttons */
#define SCREEN_MOUSE_BUTTON_LEFT  1
#define SCREEN_MOUSE_BUTTON_RIGHT 4

/* Pixel formats */
#define SCREEN_FORMAT_RGBA8888 8
#define SCREEN_FORMAT_YUV420   11
#define SCREEN_FORMAT_NV12     12
#define SCREEN_FORMAT_YV12     13

/* Usage bits */
#define SCREEN_USAGE_READ   (1 << 1)
#define SCREEN_USAGE_WRITE  (1 << 2)
#define SCREEN_USAGE_NATIVE (1 << 3)

/* Blit attributes */
#define SCREEN_BLIT_END 0

int screen_create_context(screen_context_t *ctx, int flags);
int screen_destroy_context(screen_context_t ctx);
int screen_create_window(screen_window_t *win, screen_context_t ctx);
int screen_create_window_type(screen_window_t *win, screen_context_t ctx,
                              int type);
int screen_destroy_window(screen_window_t win);
int screen_create_window_buffers(screen_window_t win, int count);
int screen_set_window_property_iv(screen_window_t win, int prop,
                                  const int *val);
int screen_get_window_property_iv(screen_window_t win, int prop, int *val);
int screen_get_window_property_pv(screen_window_t win, int prop, void **val);
int screen_set_window_property_pv(screen_window_t win, int prop, void **val);
int screen_set_window_property_cv(screen_window_t win, int prop, int len,
                                   const char *val);
int screen_get_window_property_cv(screen_window_t win, int prop, int len,
                                   char *val);
int screen_read_window(screen_window_t win, screen_buffer_t buf, int count,
                        const int *rects, int flags);
int screen_get_display_property_iv(screen_display_t disp, int prop, int *val);
int screen_get_display_property_pv(screen_display_t disp, int prop, void **val);
int screen_get_display_property_cv(screen_display_t disp, int prop, int len,
                                    char *val);
int screen_set_display_property_iv(screen_display_t disp, int prop,
                                    const int *val);
int screen_get_buffer_property_pv(screen_buffer_t buf, int prop, void **val);
int screen_get_buffer_property_iv(screen_buffer_t buf, int prop, int *val);
int screen_post_window(screen_window_t win, screen_buffer_t buf, int count,
                        const int *rects, int flags);
int screen_get_context_property_iv(screen_context_t ctx, int prop, int *val);
int screen_get_context_property_pv(screen_context_t ctx, int prop, void **val);
int screen_create_pixmap(screen_pixmap_t *pix, screen_context_t ctx);
int screen_destroy_pixmap(screen_pixmap_t pix);
int screen_set_pixmap_property_iv(screen_pixmap_t pix, int prop,
                                   const int *val);
int screen_create_pixmap_buffer(screen_pixmap_t pix);
int screen_get_pixmap_property_pv(screen_pixmap_t pix, int prop, void **val);
int screen_get_pixmap_property_iv(screen_pixmap_t pix, int prop, int *val);
int screen_read_display(screen_display_t disp, screen_buffer_t buf, int count,
                         const int *rects, int flags);
int screen_fill(screen_context_t ctx, screen_buffer_t buf, const int *attribs);
int screen_flush_context(screen_context_t ctx, int flags);

/* Input events.  The timeout is in nanoseconds: 0 polls, -1 blocks. */
int screen_create_event(screen_event_t *ev);
int screen_destroy_event(screen_event_t ev);
int screen_get_event(screen_context_t ctx, screen_event_t ev, uint64_t timeout);
int screen_get_event_property_iv(screen_event_t ev, int prop, int *val);
int screen_get_event_property_pv(screen_event_t ev, int prop, void **val);

/* Input devices */
int screen_get_device_property_iv(screen_device_t dev, int prop, int *val);
int screen_get_device_property_cv(screen_device_t dev, int prop, int len,
                                    char *val);

#ifdef __cplusplus
}
#endif

#endif /* AA_SCREEN_H */