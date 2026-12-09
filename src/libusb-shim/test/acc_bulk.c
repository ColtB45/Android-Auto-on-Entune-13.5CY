/*
 * acc_bulk - verify bulk OUT on an AOAP accessory (18d1:2d00).
 *
 * Opens the first device, claims interface 0 and writes a 16-byte packet to
 * endpoint 0x01.  A working accessory path must report COMPLETED well before
 * the timeout; DEV_NOANSWER means the device never accepted the data.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/time.h>

#include "libusb.h"

static libusb_device *g_dev;
static volatile int g_have;
static long g_start;

static int arrived_cb(libusb_context *ctx, libusb_device *dev,
                      libusb_hotplug_event ev, void *ud)
{
	(void)ctx; (void)ev; (void)ud;
	g_dev = dev;
	g_have = 1;
	return 0;
}

static long now_ms(void)
{
	struct timeval tv;

	gettimeofday(&tv, NULL);
	return (long)tv.tv_sec * 1000L + tv.tv_usec / 1000L;
}

static void cb(struct libusb_transfer *t)
{
	printf("  completion type=%d ep=%02x status=%d actual=%d at=%ldms\n",
	       t->type, t->endpoint, (int)t->status, t->actual_length,
	       now_ms() - g_start);
	fflush(stdout);
}

int main(void)
{
	libusb_hotplug_callback_handle hd;
	libusb_device_handle *h = NULL;
	struct libusb_device_descriptor dd;
	struct libusb_transfer *out;
	unsigned char *obuf;
	int i, r;

	setvbuf(stdout, NULL, _IOLBF, 0);

	r = libusb_hotplug_register_callback(NULL,
	                                      LIBUSB_HOTPLUG_EVENT_DEVICE_ARRIVED,
	                                      LIBUSB_HOTPLUG_ENUMERATE,
	                                      LIBUSB_HOTPLUG_MATCH_ANY,
	                                      LIBUSB_HOTPLUG_MATCH_ANY,
	                                      LIBUSB_HOTPLUG_MATCH_ANY,
	                                      arrived_cb, NULL, &hd);
	printf("hotplug register r=%d\n", r);

	for (i = 0; i < 20 && !g_have; i++)
		libusb_handle_events(NULL);
	if (!g_have) {
		printf("no device\n");
		return 1;
	}

	libusb_get_device_descriptor(g_dev, &dd);
	printf("device %04x:%04x\n", dd.idVendor, dd.idProduct);

	r = libusb_open(g_dev, &h);
	printf("open r=%d\n", r);
	if (r != 0)
		return 1;
	r = libusb_claim_interface(h, 0);
	printf("claim r=%d\n", r);
	if (r != 0)
		return 1;

	obuf = malloc(16);
	out = libusb_alloc_transfer(0);
	if (!obuf || !out) {
		printf("alloc failed\n");
		return 1;
	}
	memset(obuf, 0x5a, 16);

	libusb_fill_bulk_transfer(out, h, 0x01, obuf, 16, cb, NULL, 3000);

	g_start = now_ms();
	r = libusb_submit_transfer(out);
	printf("submit out r=%d at=%ldms\n", r, now_ms() - g_start);

	for (i = 0; i < 60; i++)
		libusb_handle_events(NULL);

	printf("done\n");
	return 0;
}