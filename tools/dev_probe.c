/*
 * dev_probe - list the input devices the QNX Screen server knows about.
 *
 *   dev_probe
 *
 * Uses a display-manager context (input devices are only visible to the
 * manager), then prints type, id string, vendor, product and technology
 * for every device.  SCREEN_EVENT_POINTER (6) is a pointer,
 * SCREEN_EVENT_MTOUCH_TOUCH (100) a multi-touch panel.
 */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <screen/screen.h>

#define DM_CONTEXT (1 << 3)

#define SCREEN_PROPERTY_DEVICE_COUNT 98
#define SCREEN_PROPERTY_DEVICES      101
#define SCREEN_PROPERTY_VENDOR       119
#define SCREEN_PROPERTY_PRODUCT      120
#define SCREEN_PROPERTY_TECHNOLOGY   129

static void getStr(screen_device_t dev, int prop, const char *name) {
  char buf[128];
  memset(buf, 0, sizeof(buf));
  errno = 0;
  int rc = screen_get_device_property_cv(dev, prop, sizeof(buf) - 1, buf);
  printf("    %-12s rc=%d errno=%d '%s'\n", name, rc, errno, buf);
}

int main(void) {
  setvbuf(stdout, NULL, _IONBF, 0);

  screen_context_t ctx = 0;
  errno = 0;
  int rc = screen_create_context(&ctx, DM_CONTEXT);
  printf("create_context(dm) rc=%d errno=%d\n", rc, errno);
  if (rc != 0) return 1;

  int count = -1;
  errno = 0;
  rc = screen_get_context_property_iv(ctx, SCREEN_PROPERTY_DEVICE_COUNT,
                                       &count);
  printf("device_count rc=%d errno=%d -> %d\n", rc, errno, count);
  if (count <= 0) return 0;

  screen_device_t *devs = calloc((size_t)count, sizeof(*devs));
  errno = 0;
  rc = screen_get_context_property_pv(ctx, SCREEN_PROPERTY_DEVICES,
                                       (void **)devs);
  printf("devices rc=%d errno=%d\n", rc, errno);

  for (int i = 0; i < count; ++i) {
    if (devs[i] == 0) continue;
    int type = -1, tech = -1;
    screen_get_device_property_iv(devs[i], SCREEN_PROPERTY_TYPE, &type);
    screen_get_device_property_iv(devs[i], SCREEN_PROPERTY_TECHNOLOGY, &tech);
    printf("  device %d handle=%p type=%d technology=%d\n", i,
           (void *)devs[i], type, tech);
    getStr(devs[i], SCREEN_PROPERTY_ID_STRING, "id_string");
    getStr(devs[i], SCREEN_PROPERTY_VENDOR, "vendor");
    getStr(devs[i], SCREEN_PROPERTY_PRODUCT, "product");
  }

  free(devs);
  screen_destroy_context(ctx);
  return 0;
}