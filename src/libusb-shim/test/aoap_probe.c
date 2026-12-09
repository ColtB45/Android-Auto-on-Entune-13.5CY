/*
 * aoap_probe - Android Open Accessory Protocol handshake probe.
 *
 * Drives the QNX libusb-1.0 shim (libusb_qnx.c) through the same sequence
 * aasdk's AOAPDevice uses:
 *
 *   libusb_hotplug_register_callback(ENUMERATE)
 *   libusb_get_device_descriptor
 *   libusb_open
 *   libusb_get_config_descriptor
 *   libusb_claim_interface(0)
 *   ACC_REQ_GET_PROTOCOL   (0xC0, 51, wLength 2)
 *   ACC_REQ_SEND_STRING    (0x40, 52, wIndex = string id)
 *   ACC_REQ_START          (0x40, 53, wLength 0)
 *
 * The shim builds its device list from io-usb hotplug events, so the
 * hotplug registration must happen before any device is visible.  The
 * ENUMERATE flag makes the shim drain devices that are already attached.
 *
 * After ACC_REQ_START the phone re-enumerates as an accessory
 * (vid 0x18d1, pid 0x2d00/0x2d01).  The probe keeps watching hotplug
 * for that arrival so the new descriptor set can be inspected.
 *
 * Usage:
 *   aoap_probe            one pass over attached devices, then watch
 *   aoap_probe list       print attached devices and exit
 *   aoap_probe watch N    watch hotplug for N seconds (default 20)
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <unistd.h>
#include <libusb.h>

#define ACC_REQ_GET_PROTOCOL 51
#define ACC_REQ_SEND_STRING  52
#define ACC_REQ_START        53

#define ACC_STR_MANUFACTURER 0
#define ACC_STR_MODEL        1
#define ACC_STR_DESCRIPTION  2
#define ACC_STR_VERSION      3
#define ACC_STR_URI          4
#define ACC_STR_SERIAL       5

/*
 * These are the values aasdk's AccessoryModeQueryFactory sends.  The
 * phone's Android Auto app filters on manufacturer/model, so custom
 * strings leave the accessory session idle (bulk endpoints just NAK).
 */
static const char *acc_strings[] = {
	"Android",
	"Android Auto",
	"Android Auto",
	"2.0.1",
	"https://f1xstudio.com",
	"HU-AAAAAA001",
};

static int g_handshake = 1;

static const char *str_name(int id)
{
	switch (id) {
	case ACC_STR_MANUFACTURER: return "manufacturer";
	case ACC_STR_MODEL:        return "model";
	case ACC_STR_DESCRIPTION:  return "description";
	case ACC_STR_VERSION:      return "version";
	case ACC_STR_URI:          return "uri";
	case ACC_STR_SERIAL:       return "serial";
	default:                   return "?";
	}
}

static void dump_config(libusb_device *dev)
{
	struct libusb_config_descriptor *cfg = NULL;
	int i, j, r;

	r = libusb_get_config_descriptor(dev, 0, &cfg);
	if (r != 0) {
		printf("  cfg r=%d (%s)\n", r, libusb_error_name(r));
		return;
	}
	printf("  cfg val=%d niface=%d\n", cfg->bConfigurationValue,
	       cfg->bNumInterfaces);
	for (i = 0; i < cfg->bNumInterfaces; i++) {
		for (j = 0; j < cfg->interface[i].num_altsetting; j++) {
			const struct libusb_interface_descriptor *id =
				&cfg->interface[i].altsetting[j];
			int k;
			printf("  if%d alt%d cls=%02x sub=%02x proto=%02x neps=%d\n",
			       id->bInterfaceNumber, id->bAlternateSetting,
			       id->bInterfaceClass, id->bInterfaceSubClass,
			       id->bInterfaceProtocol, id->bNumEndpoints);
			for (k = 0; k < id->bNumEndpoints; k++) {
				const struct libusb_endpoint_descriptor *ep =
					&id->endpoint[k];
				printf("    ep%02x attr=%02x mps=%d int=%d\n",
				       ep->bEndpointAddress, ep->bmAttributes,
				       ep->wMaxPacketSize, ep->bInterval);
			}
		}
	}
	libusb_free_config_descriptor(cfg);
}

static void hexdump(const char *tag, const unsigned char *p, int n)
{
	int i;
	printf("  %s", tag);
	for (i = 0; i < n; i++)
		printf(" %02x", p[i]);
	printf("\n");
}

static int aoap_handshake(libusb_device_handle *h)
{
	unsigned char buf[32];
	int r, version, id;

	printf("  --- AOAP handshake start ---\n");
	fflush(stdout);

	/* sanity: standard GET_DESCRIPTOR through the same sync URB path */
	memset(buf, 0xcc, sizeof(buf));
	r = libusb_control_transfer(h, 0x80, 6 /*GET_DESCRIPTOR*/, 0x0100, 0,
	                             buf, 18, 2000);
	printf("  GET_DESCRIPTOR r=%d\n", r);
	if (r > 0)
		hexdump("devdesc", buf, r);

	memset(buf, 0, sizeof(buf));
	r = libusb_control_transfer(h, 0xC0, ACC_REQ_GET_PROTOCOL, 0, 0,
	                             buf, 2, 2000);
	printf("  GET_PROTOCOL r=%d\n", r);
	if (r > 0)
		hexdump("protocol", buf, r);
	if (r != 2)
		return -1;

	version = buf[0] | (buf[1] << 8);
	printf("  AOAP version=%d\n", version);
	if (version < 1) {
		printf("  device does not support AOAP\n");
		return -1;
	}

	for (id = ACC_STR_MANUFACTURER; id <= ACC_STR_URI; id++) {
		const char *s = acc_strings[id];
		int len = (int)strlen(s) + 1;

		r = libusb_control_transfer(h, 0x40, ACC_REQ_SEND_STRING, 0,
		                             (uint16_t)id, (unsigned char *)s,
		                             (uint16_t)len, 2000);
		printf("  SEND_STRING %-12s r=%d\n", str_name(id), r);
		if (r < 0)
			return -1;
	}

	r = libusb_control_transfer(h, 0x40, ACC_REQ_START, 0, 0, NULL, 0,
	                             2000);
	printf("  ACC_START r=%d\n", r);
	if (r < 0)
		return -1;

	printf("  accessory mode requested; device should re-enumerate\n");
	return 0;
}

/*
 * The phone re-enumerates as 18d1:2d00 (or :2d01) a moment after
 * ACC_REQ_START, so the first open attempts can still hit the old
 * instance.  Retry briefly, then write a packet to the accessory bulk OUT
 * endpoint to prove the data path works.
 */
static void accessory_test(libusb_device *dev)
{
	libusb_device_handle *h = NULL;
	int r, i;

	for (i = 0; i < 15; i++) {
		r = libusb_open(dev, &h);
		if (r == 0)
			break;
		usleep(200000);
	}
	printf("  accessory open r=%d (%s) after %d tries\n",
	       r, libusb_error_name(r), i + 1);
	if (r != 0)
		return;

	dump_config(dev);

	r = libusb_claim_interface(h, 0);
	printf("  accessory claim r=%d (%s)\n", r, libusb_error_name(r));
	if (r == 0) {
		unsigned char pkt[16];
		int got = 0;

		/*
		 * aasdk's SSLWrapper calls SSL_set_connect_state(), so the
		 * head unit is the TLS client: it must send the ClientHello
		 * first.  The phone (TLS server) therefore stays quiet on the
		 * IN endpoint until it receives one, but it does read OUT.
		 * A successful OUT write proves the accessory data path.
		 */
		memset(pkt, 0x5a, sizeof(pkt));
		r = libusb_bulk_transfer(h, 0x01, pkt, sizeof(pkt), &got, 3000);
		printf("  accessory bulk OUT r=%d (%s) got=%d\n",
		       r, libusb_error_name(r), got);
		libusb_release_interface(h, 0);
	}
	libusb_close(h);
}

static void probe_device(libusb_device *dev)
{
	struct libusb_device_descriptor dd;
	libusb_device_handle *h = NULL;
	int r, iface = 0;

	memset(&dd, 0, sizeof(dd));
	r = libusb_get_device_descriptor(dev, &dd);
	if (r != 0) {
		printf("device desc r=%d (%s)\n", r, libusb_error_name(r));
		return;
	}

	printf("device %04x:%04x cls=%02x sub=%02x proto=%02x "
	       "bus=%d addr=%d speed=%d\n",
	       dd.idVendor, dd.idProduct, dd.bDeviceClass, dd.bDeviceSubClass,
	       dd.bDeviceProtocol, libusb_get_bus_number(dev),
	       libusb_get_device_address(dev), libusb_get_device_speed(dev));

	if (dd.bDeviceClass == 0x09) {
		printf("  hub, skipping\n");
		return;
	}

	if (dd.idVendor == 0x18d1 &&
	    (dd.idProduct == 0x2d00 || dd.idProduct == 0x2d01)) {
		accessory_test(dev);
		return;
	}

	r = libusb_open(dev, &h);
	printf("  open r=%d (%s)\n", r, libusb_error_name(r));
	if (r != 0)
		return;

	dump_config(dev);

	r = libusb_claim_interface(h, iface);
	printf("  claim if%d r=%d (%s)\n", iface, r, libusb_error_name(r));
	if (r == 0) {
		if (g_handshake)
			aoap_handshake(h);
		libusb_release_interface(h, iface);
	}

	libusb_close(h);
}

/*
 * libusbdi runs hotplug callbacks on the same thread that delivers URB
 * completions, so a synchronous transfer issued here would deadlock.  Do
 * what aasdk does: just record the device and let the main thread (which
 * calls libusb_handle_events) do the work.
 */
static libusb_device *g_pending_dev;
static volatile int g_pending;

static int arrived_cb(libusb_context *ctx, libusb_device *dev,
                      libusb_hotplug_event ev, void *ud)
{
	(void)ctx; (void)ud;
	printf("hotplug ev=%d\n", (int)ev);
	g_pending_dev = dev;
	g_pending = 1;
	return 0;
}

static void drain_pending(void)
{
	libusb_device *dev;

	if (!g_pending)
		return;
	g_pending = 0;
	dev = g_pending_dev;
	g_pending_dev = NULL;
	if (dev != NULL)
		probe_device(dev);
}

int main(int argc, char **argv)
{
	libusb_hotplug_callback_handle hd;
	int watch_secs = 20;
	int list_only = 0;
	int r, i;

	setvbuf(stdout, NULL, _IOLBF, 0);

	if (argc > 1 && strcmp(argv[1], "list") == 0)
		list_only = 1;
	if (argc > 2 && strcmp(argv[1], "watch") == 0)
		watch_secs = atoi(argv[2]);
	if (list_only)
		g_handshake = 0;

	r = libusb_hotplug_register_callback(NULL,
	                                      LIBUSB_HOTPLUG_EVENT_DEVICE_ARRIVED,
	                                      LIBUSB_HOTPLUG_ENUMERATE,
	                                      LIBUSB_HOTPLUG_MATCH_ANY,
	                                      LIBUSB_HOTPLUG_MATCH_ANY,
	                                      LIBUSB_HOTPLUG_MATCH_ANY,
	                                      arrived_cb, NULL, &hd);
	printf("hotplug register r=%d handle=%d\n", r, hd);
	if (r != 0)
		return 1;

	/* let the ENUMERATE drain run */
	for (i = 0; i < 5; i++) {
		libusb_handle_events(NULL);
		drain_pending();
	}

	if (list_only) {
		libusb_hotplug_deregister_callback(NULL, hd);
		libusb_exit(NULL);
		return 0;
	}

	printf("watching hotplug for %d s\n", watch_secs);
	for (i = 0; i < watch_secs * 10; i++) {
		libusb_handle_events(NULL);
		drain_pending();
	}

	libusb_hotplug_deregister_callback(NULL, hd);
	libusb_exit(NULL);
	printf("done\n");
	return 0;
}