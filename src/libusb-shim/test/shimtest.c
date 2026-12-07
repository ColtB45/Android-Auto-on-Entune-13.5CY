/* libusb-shim smoke test: hotplug enumeration + descriptor + open path. */
#include <stdio.h>
#include <string.h>
#include <libusb.h>

static int cb(libusb_context *ctx, libusb_device *dev,
              libusb_hotplug_event ev, void *ud)
{
	struct libusb_device_descriptor dd;
	libusb_device_handle *h = NULL;
	struct libusb_config_descriptor *cfg = NULL;
	int r;

	(void)ctx; (void)ud;
	memset(&dd, 0, sizeof(dd));

	r = libusb_get_device_descriptor(dev, &dd);
	printf("hotplug ev=%d r=%d vid=%04x pid=%04x cls=%02x\n",
	       (int)ev, r, dd.idVendor, dd.idProduct, dd.bDeviceClass);
	fflush(stdout);
	if (r != 0)
		return 0;

	printf("  bus=%d addr=%d speed=%d\n",
	       libusb_get_bus_number(dev), libusb_get_device_address(dev),
	       (int)libusb_get_device_speed(dev));

	r = libusb_open(dev, &h);
	printf("  open r=%d (%s)\n", r, libusb_error_name(r));
	fflush(stdout);
	if (r != 0)
		return 0;

	r = libusb_get_config_descriptor(dev, 0, &cfg);
	printf("  cfg r=%d\n", r);
	fflush(stdout);
	if (r == 0) {
		int i, j;
		printf("  niface=%d cfgval=%d\n", cfg->bNumInterfaces,
		       cfg->bConfigurationValue);
		for (i = 0; i < cfg->bNumInterfaces; i++) {
			for (j = 0; j < cfg->interface[i].num_altsetting; j++) {
				const struct libusb_interface_descriptor *id =
					&cfg->interface[i].altsetting[j];
				printf("  if%d alt%d cls=%02x sub=%02x proto=%02x neps=%d\n",
				       id->bInterfaceNumber, id->bAlternateSetting,
				       id->bInterfaceClass, id->bInterfaceSubClass,
				       id->bInterfaceProtocol, id->bNumEndpoints);
			}
		}
		libusb_free_config_descriptor(cfg);
	}

	r = libusb_claim_interface(h, 0);
	printf("  claim r=%d\n", r);
	fflush(stdout);
	if (r == 0) {
		unsigned char buf[16];
		int got = 0;
		memset(buf, 0, sizeof(buf));
		r = libusb_control_transfer(h, 0x80, 0x06, 0x0100, 0, buf, 18, 2000);
		printf("  getdesc r=%d\n", r);
		if (r > 0) {
			for (got = 0; got < r && got < 8; got++)
				printf("    %02x", buf[got]);
			printf("\n");
		}
		libusb_release_interface(h, 0);
	}
	libusb_close(h);
	return 0;
}

int main(void)
{
	libusb_hotplug_callback_handle hd;
	int r, i;

	r = libusb_hotplug_register_callback(NULL,
	                                      LIBUSB_HOTPLUG_EVENT_DEVICE_ARRIVED,
	                                      LIBUSB_HOTPLUG_ENUMERATE,
	                                      LIBUSB_HOTPLUG_MATCH_ANY,
	                                      LIBUSB_HOTPLUG_MATCH_ANY,
	                                      LIBUSB_HOTPLUG_MATCH_ANY,
	                                      cb, NULL, &hd);
	printf("register r=%d handle=%d\n", r, hd);
	fflush(stdout);

	for (i = 0; i < 10; i++)
		libusb_handle_events(NULL);

	libusb_hotplug_deregister_callback(NULL, hd);
	printf("done\n");
	return 0;
}
