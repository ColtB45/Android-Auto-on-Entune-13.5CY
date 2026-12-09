/*
 * async_test - exercise the shim's asynchronous transfer path.
 *
 * Submits a bulk IN (which will sit until the 3 s timeout because the
 * accessory is not streaming yet) and, immediately afterwards, a control
 * GET_DESCRIPTOR.  If the control transfer completes first the worker
 * threads really overlap; if the bulk IN never reports back the async
 * completion path is broken.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/time.h>

#include "libusb.h"

static libusb_device *g_dev;
static volatile int g_have;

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

static long g_start;

static void cb(struct libusb_transfer *t)
{
	printf("  completion type=%d ep=%02x status=%d actual=%d at=%ldms\n",
	       t->type, t->endpoint, (int)t->status, t->actual_length,
	       now_ms() - g_start);
	if (t->type == LIBUSB_TRANSFER_TYPE_CONTROL) {
		int i;
		unsigned char *p = t->buffer + LIBUSB_CONTROL_SETUP_SIZE;

		printf("  ctl data:");
		for (i = 0; i < t->actual_length - (int)LIBUSB_CONTROL_SETUP_SIZE &&
		            i < 18; i++)
			printf(" %02x", p[i]);
		printf("\n");
	}
	fflush(stdout);
}

int main(void)
{
	libusb_hotplug_callback_handle hd;
	libusb_device_handle *h = NULL;
	struct libusb_transfer *bulk, *ctl;
	unsigned char *bbuf, *cbuf;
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

	r = libusb_open(g_dev, &h);
	printf("open r=%d\n", r);
	if (r != 0)
		return 1;
	r = libusb_claim_interface(h, 0);
	printf("claim r=%d\n", r);
	if (r != 0)
		return 1;

	bbuf = malloc(512);
	cbuf = malloc(LIBUSB_CONTROL_SETUP_SIZE + 18);
	bulk = libusb_alloc_transfer(0);
	ctl = libusb_alloc_transfer(0);
	if (!bbuf || !cbuf || !bulk || !ctl) {
		printf("alloc failed\n");
		return 1;
	}

	libusb_fill_bulk_transfer(bulk, h, 0x81, bbuf, 512, cb, NULL, 3000);
	libusb_fill_control_transfer(ctl, h, cbuf, cb, NULL, 2000);
	libusb_fill_control_setup(cbuf, 0x80, 6 /*GET_DESCRIPTOR*/, 0x0100, 0, 18);

	g_start = now_ms();
	r = libusb_submit_transfer(bulk);
	printf("submit bulk r=%d at=%ldms\n", r, now_ms() - g_start);
	r = libusb_submit_transfer(ctl);
	printf("submit ctl  r=%d at=%ldms\n", r, now_ms() - g_start);

	{
		struct libusb_transfer *out = libusb_alloc_transfer(0);
		unsigned char *obuf = malloc(16);

		if (out && obuf) {
			memset(obuf, 0x5a, 16);
			libusb_fill_bulk_transfer(out, h, 0x01, obuf, 16, cb,
			                           NULL, 2000);
			r = libusb_submit_transfer(out);
			printf("submit out  r=%d at=%ldms\n", r, now_ms() - g_start);
		}
	}

	for (i = 0; i < 200; i++)
		libusb_handle_events(NULL);

	printf("done\n");
	return 0;
}