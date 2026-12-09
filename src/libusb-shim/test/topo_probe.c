/*
 * topo_probe.c - discover already-attached USB devices via the QNX USB DDK.
 *
 * The DDK does not replay insertion events to a client that connects after a
 * device is already on the bus, so libusb_hotplug_register_callback's
 * LIBUSB_HOTPLUG_ENUMERATE drain sees nothing.  This probe checks whether
 * usbd_topology() can enumerate the bus and whether usbd_attach() accepts an
 * instance whose generation is unknown (0).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/usbdi.h>

static struct usbd_connection *g_conn;

static void insertion(struct usbd_connection *c, usbd_device_instance_t *i)
{
	(void)c;
	printf("  insertion path=%d devno=%d gen=%d vid=%04x did=%04x\n",
	       i->path, i->devno, i->generation, i->ident.vendor,
	       i->ident.device);
}

static void removal(struct usbd_connection *c, usbd_device_instance_t *i)
{
	(void)c;
	printf("  removal   path=%d devno=%d gen=%d\n", i->path, i->devno,
	       i->generation);
}

static void event(struct usbd_connection *c, usbd_device_instance_t *i,
                  _Uint16t t)
{
	(void)c; (void)i; (void)t;
}

static int connect_bus(void)
{
	usbd_connect_parm_t parm;
	usbd_device_ident_t wild;
	usbd_funcs_t funcs;
	int r;

	memset(&parm, 0, sizeof(parm));
	memset(&wild, 0xff, sizeof(wild));
	memset(&funcs, 0, sizeof(funcs));

	funcs.nentries = _USBDI_NFUNCS;
	funcs.insertion = insertion;
	funcs.removal = removal;
	funcs.event = event;

	parm.path = "/dev/io-usb/io-usb";
	parm.ident = &wild;
	parm.funcs = &funcs;
	parm.evtbufsz = 4096;
	parm.evtprio = 21;

	r = usbd_connect(&parm, &g_conn);
	printf("usbd_connect r=%d\n", r);
	return r;
}

int main(int argc, char **argv)
{
	usbd_bus_topology_t tp;
	usbd_hcd_info_t info;
	usbd_device_ident_t wild;
	int r, d, g, i;
	int settle = 2;

	if (argc > 1)
		settle = atoi(argv[1]);

	if (connect_bus() != 0)
		return 1;

	/* give io-usb a chance to deliver any queued insertion events */
	for (i = 0; i < settle * 10; i++)
		usleep(100000);

	memset(&info, 0, sizeof(info));
	r = usbd_hcd_info(g_conn, &info);
	printf("hcd_info r=%d controller=%.8s ndev=%d vusb=%d vusbd=%d\n",
	       r, info.controller, info.ndev, info.vusb, info.vusbd);

	memset(&tp, 0, sizeof(tp));
	r = usbd_topology(g_conn, &tp);
	printf("topology r=%d\n", r);
	for (d = 0; d < 64; d++) {
		usbd_port_attachment_t *p = &tp.ports[d];
		if (p->upstream_port == 0xff && p->upstream_devno == 0xff)
			continue;
		printf("  devno %2d: parent=%d port=%d speed=%d hc=%d\n",
		       d, p->upstream_devno, p->upstream_port,
		       p->upstream_port_speed, p->upstream_hc);
	}

	/* try to attach each discovered devno with an unknown generation */
	memset(&wild, 0xff, sizeof(wild));
	for (d = 1; d < 64; d++) {
		usbd_port_attachment_t *p = &tp.ports[d];
		if (p->upstream_port == 0xff && p->upstream_devno == 0xff)
			continue;
		for (g = 0; g < 4; g++) {
			usbd_device_instance_t inst;
			struct usbd_device *dev = NULL;
			unsigned char dd[18];

			memset(&inst, 0, sizeof(inst));
			inst.path = 0;
			inst.devno = (_Uint8t)d;
			inst.generation = (_Uint16t)g;
			inst.ident = wild;

			r = usbd_attach(g_conn, &inst, 0, &dev);
			printf("  attach devno=%d gen=%d r=%d dev=%p\n",
			       d, g, r, (void *)dev);
			if (r != 0 || dev == NULL)
				continue;

			memset(dd, 0, sizeof(dd));
			r = usbd_descriptor(dev, 0, USB_DESC_DEVICE, 0, 0, 0,
			                    dd, sizeof(dd));
			printf("    desc r=%d len=%d type=%d vid=%02x%02x "
			       "did=%02x%02x cls=%02x\n", r, dd[0], dd[1],
			       dd[9], dd[8], dd[11], dd[10], dd[4]);
			usbd_detach(dev);
			break;
		}
	}

	usbd_disconnect(g_conn);
	printf("done\n");
	return 0;
}