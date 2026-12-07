/*
 * libusb_qnx.c - libusb-1.0 compatible shim over the QNX 6.5 USB DDK
 *                (libusbdi.so.2)
 *
 * Design notes
 * ------------
 *  - One global connection to /dev/io-usb/io-usb.  libusb_init() creates it
 *    lazily; a NULL libusb_context is tolerated everywhere (aasdk never calls
 *    libusb_init/libusb_exit itself).
 *  - usbd_attach() is deferred until libusb_open() so that devices owned by
 *    a class driver (devb-umass, ...) simply fail with LIBUSB_ERROR_BUSY.
 *  - The device descriptor is synthesised from the hotplug insertion
 *    instance (usbd_device_instance_t.ident) because aasdk calls
 *    libusb_get_device_descriptor() *before* libusb_open().
 *  - Raw configuration descriptor bytes are fetched with usbd_descriptor()
 *    and parsed into real libusb structures in one heap block.
 *  - Transfers use asynchronous usbd_io() with a completion callback so bulk
 *    IN and OUT can be in flight at the same time.  Completions are queued
 *    and dispatched from libusb_handle_events().
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <pthread.h>
#include <sys/time.h>
#include <sys/usbdi.h>

#include "libusb.h"

#define SHIM_MAX_HOTPLUG   16
#define SHIM_MAX_DEVICES   64
#define SHIM_MAX_ENDPOINTS 32

/* ------------------------------------------------------------------ */
/* internal objects                                                   */
/* ------------------------------------------------------------------ */

struct shim_xfer {
	struct usbd_urb  *urb;
	struct usbd_pipe *pipe;
	struct libusb_transfer *t;
	volatile int      done;
	int               sync;      /* synchronous helper: do not queue */
	int               urb_status;
	int               urb_len;
	int               submitted;
	int               cancelled;
	struct shim_xfer *next;      /* completion queue link */
};

struct libusb_device {
	int                        refcount;
	int                        in_use;
	usbd_device_instance_t     inst;
	struct usbd_device        *udev;      /* non-NULL once attached */
	struct libusb_device_descriptor desc;
	int                        have_desc;
	int                        open_count;
};

struct shim_hotplug {
	int                        handle;
	int                        in_use;
	libusb_hotplug_event      events;
	int                        vendor_id;
	int                        product_id;
	int                        dev_class;
	libusb_hotplug_callback_fn cb_fn;
	void                      *user_data;
};

struct libusb_context {
	int                        connected;
	struct usbd_connection    *conn;
	struct libusb_device     *devices[SHIM_MAX_DEVICES];
	int                        ndevices;
	struct shim_hotplug        hotplug[SHIM_MAX_HOTPLUG];
	int                        nhotplug;
	int                        next_handle;
	struct shim_xfer          *completed_head;
	struct shim_xfer          *completed_tail;
	int                        inited;
};

static struct libusb_context g_ctx;
static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t  g_cond = PTHREAD_COND_INITIALIZER;

/* ------------------------------------------------------------------ */
/* helpers                                                            */
/* ------------------------------------------------------------------ */

static struct libusb_context *ctx_of(libusb_context *ctx)
{
	return ctx != NULL ? ctx : &g_ctx;
}

static struct shim_xfer *xfer_priv(struct libusb_transfer *t)
{
	size_t sz = sizeof(struct libusb_transfer);
	if (t->num_iso_packets > 0)
		sz += (size_t)(t->num_iso_packets - 1) *
		      sizeof(struct libusb_iso_packet_descriptor);
	return (struct shim_xfer *)((char *)t + sz);
}

static void completion_push(struct libusb_context *ctx, struct shim_xfer *x)
{
	x->next = NULL;
	if (ctx->completed_tail != NULL)
		ctx->completed_tail->next = x;
	else
		ctx->completed_head = x;
	ctx->completed_tail = x;
}

static struct shim_xfer *completion_pop(struct libusb_context *ctx)
{
	struct shim_xfer *x = ctx->completed_head;
	if (x != NULL) {
		ctx->completed_head = x->next;
		if (ctx->completed_head == NULL)
			ctx->completed_tail = NULL;
		x->next = NULL;
	}
	return x;
}

static int instance_matches(const usbd_device_instance_t *a,
                            const usbd_device_instance_t *b)
{
	return a->path == b->path && a->devno == b->devno &&
	       a->generation == b->generation;
}

static struct libusb_device *device_find(struct libusb_context *ctx,
                                          const usbd_device_instance_t *inst)
{
	int i;
	for (i = 0; i < ctx->ndevices; i++)
		if (instance_matches(&ctx->devices[i]->inst, inst))
			return ctx->devices[i];
	return NULL;
}

/* ------------------------------------------------------------------ */
/* io-usb connection                                                  */
/* ------------------------------------------------------------------ */

static void shim_insertion(struct usbd_connection *c,
                            usbd_device_instance_t *inst)
{
	struct libusb_context *ctx = &g_ctx;
	struct libusb_device *dev;
	struct shim_hotplug cbs[SHIM_MAX_HOTPLUG];
	int ncbs = 0, i;

	(void)c;

	pthread_mutex_lock(&g_lock);

	dev = device_find(ctx, inst);
	if (dev == NULL && ctx->ndevices < SHIM_MAX_DEVICES) {
		dev = (struct libusb_device *)calloc(1, sizeof(*dev));
		if (dev != NULL) {
			dev->refcount = 1;
			dev->inst = *inst;
			ctx->devices[ctx->ndevices++] = dev;
		}
	}
	if (dev == NULL) {
		pthread_mutex_unlock(&g_lock);
		return;
	}

	/* remember the ident so libusb_open() can attach without a bus scan */
	for (i = 0; i < ctx->nhotplug; i++) {
		struct shim_hotplug *h = &ctx->hotplug[i];
		if (!h->in_use)
			continue;
		if ((h->events & LIBUSB_HOTPLUG_EVENT_DEVICE_ARRIVED) == 0)
			continue;
		if (h->vendor_id != LIBUSB_HOTPLUG_MATCH_ANY &&
		    h->vendor_id != (int)inst->ident.vendor)
			continue;
		if (h->product_id != LIBUSB_HOTPLUG_MATCH_ANY &&
		    h->product_id != (int)inst->ident.device)
			continue;
		if (h->dev_class != LIBUSB_HOTPLUG_MATCH_ANY &&
		    h->dev_class != (int)inst->ident.dclass)
			continue;
		cbs[ncbs++] = *h;
	}

	pthread_mutex_unlock(&g_lock);

	/* invoke outside the lock: the callback re-enters the shim */
	for (i = 0; i < ncbs; i++)
		cbs[i].cb_fn(ctx, dev, LIBUSB_HOTPLUG_EVENT_DEVICE_ARRIVED,
		             cbs[i].user_data);
}

static void shim_removal(struct usbd_connection *c,
                          usbd_device_instance_t *inst)
{
	struct libusb_context *ctx = &g_ctx;
	struct libusb_device *dev;
	struct shim_hotplug cbs[SHIM_MAX_HOTPLUG];
	int ncbs = 0, i;

	(void)c;

	pthread_mutex_lock(&g_lock);
	dev = device_find(ctx, inst);
	if (dev != NULL) {
		for (i = 0; i < ctx->nhotplug; i++) {
			struct shim_hotplug *h = &ctx->hotplug[i];
			if (!h->in_use)
				continue;
			if ((h->events & LIBUSB_HOTPLUG_EVENT_DEVICE_LEFT) == 0)
				continue;
			if (h->vendor_id != LIBUSB_HOTPLUG_MATCH_ANY &&
			    h->vendor_id != (int)inst->ident.vendor)
				continue;
			if (h->product_id != LIBUSB_HOTPLUG_MATCH_ANY &&
			    h->product_id != (int)inst->ident.device)
				continue;
			if (h->dev_class != LIBUSB_HOTPLUG_MATCH_ANY &&
			    h->dev_class != (int)inst->ident.dclass)
				continue;
			cbs[ncbs++] = *h;
		}
	}
	pthread_mutex_unlock(&g_lock);

	for (i = 0; i < ncbs; i++)
		cbs[i].cb_fn(ctx, dev, LIBUSB_HOTPLUG_EVENT_DEVICE_LEFT,
		             cbs[i].user_data);
}

static void shim_event(struct usbd_connection *c,
                       usbd_device_instance_t *inst, _Uint16t type)
{
	(void)c; (void)inst; (void)type;
}

static int shim_connect(struct libusb_context *ctx)
{
	usbd_connect_parm_t parm;
	usbd_device_ident_t wild;
	usbd_funcs_t funcs;
	int r;

	if (ctx->connected)
		return 0;

	memset(&parm, 0, sizeof(parm));
	memset(&wild, 0xff, sizeof(wild));
	memset(&funcs, 0, sizeof(funcs));

	funcs.nentries = _USBDI_NFUNCS;
	funcs.insertion = shim_insertion;
	funcs.removal = shim_removal;
	funcs.event = shim_event;

	parm.path = "/dev/io-usb/io-usb";
	parm.ident = &wild;
	parm.funcs = &funcs;
	parm.evtbufsz = 4096;
	parm.evtprio = 21;

	r = usbd_connect(&parm, &ctx->conn);
	if (r != 0) {
		ctx->conn = NULL;
		return -1;
	}
	ctx->connected = 1;
	return 0;
}

/* ------------------------------------------------------------------ */
/* core                                                               */
/* ------------------------------------------------------------------ */

int libusb_init(libusb_context **ctx)
{
	struct libusb_context *c = ctx_of(ctx != NULL ? *ctx : NULL);

	if (c->inited)
		return 0;

	pthread_mutex_lock(&g_lock);
	if (!c->inited) {
		c->next_handle = 1;
		if (shim_connect(c) != 0) {
			pthread_mutex_unlock(&g_lock);
			return LIBUSB_ERROR_OTHER;
		}
		c->inited = 1;
	}
	pthread_mutex_unlock(&g_lock);

	if (ctx != NULL)
		*ctx = c;
	return 0;
}

void libusb_exit(libusb_context *ctx)
{
	struct libusb_context *c = ctx_of(ctx);
	int i;

	pthread_mutex_lock(&g_lock);
	if (c->connected) {
		usbd_disconnect(c->conn);
		c->conn = NULL;
		c->connected = 0;
	}
	for (i = 0; i < c->ndevices; i++) {
		struct libusb_device *d = c->devices[i];
		if (d->udev != NULL) {
			usbd_detach(d->udev);
			d->udev = NULL;
		}
		free(d);
	}
	c->ndevices = 0;
	c->inited = 0;
	pthread_mutex_unlock(&g_lock);
}

void libusb_set_debug(libusb_context *ctx, int level)
{
	(void)ctx; (void)level;
}

int libusb_set_option(libusb_context *ctx, int option, ...)
{
	(void)ctx; (void)option;
	return 0;
}

const char *libusb_error_name(int errcode)
{
	switch (errcode) {
	case LIBUSB_SUCCESS:            return "LIBUSB_SUCCESS";
	case LIBUSB_ERROR_IO:           return "LIBUSB_ERROR_IO";
	case LIBUSB_ERROR_INVALID_PARAM:return "LIBUSB_ERROR_INVALID_PARAM";
	case LIBUSB_ERROR_ACCESS:       return "LIBUSB_ERROR_ACCESS";
	case LIBUSB_ERROR_NO_DEVICE:    return "LIBUSB_ERROR_NO_DEVICE";
	case LIBUSB_ERROR_NOT_FOUND:    return "LIBUSB_ERROR_NOT_FOUND";
	case LIBUSB_ERROR_BUSY:         return "LIBUSB_ERROR_BUSY";
	case LIBUSB_ERROR_TIMEOUT:      return "LIBUSB_ERROR_TIMEOUT";
	case LIBUSB_ERROR_OVERFLOW:     return "LIBUSB_ERROR_OVERFLOW";
	case LIBUSB_ERROR_PIPE:         return "LIBUSB_ERROR_PIPE";
	case LIBUSB_ERROR_INTERRUPTED:  return "LIBUSB_ERROR_INTERRUPTED";
	case LIBUSB_ERROR_NO_MEM:       return "LIBUSB_ERROR_NO_MEM";
	case LIBUSB_ERROR_NOT_SUPPORTED:return "LIBUSB_ERROR_NOT_SUPPORTED";
	default:                        return "LIBUSB_ERROR_OTHER";
	}
}

const char *libusb_strerror(int errcode)
{
	switch (errcode) {
	case LIBUSB_SUCCESS:            return "Success";
	case LIBUSB_ERROR_IO:           return "Input/output error";
	case LIBUSB_ERROR_INVALID_PARAM:return "Invalid parameter";
	case LIBUSB_ERROR_ACCESS:       return "Access denied";
	case LIBUSB_ERROR_NO_DEVICE:    return "No such device";
	case LIBUSB_ERROR_NOT_FOUND:    return "Entity not found";
	case LIBUSB_ERROR_BUSY:         return "Resource busy";
	case LIBUSB_ERROR_TIMEOUT:      return "Operation timed out";
	case LIBUSB_ERROR_OVERFLOW:     return "Overflow";
	case LIBUSB_ERROR_PIPE:         return "Pipe error";
	case LIBUSB_ERROR_INTERRUPTED:  return "System call interrupted";
	case LIBUSB_ERROR_NO_MEM:       return "Insufficient memory";
	case LIBUSB_ERROR_NOT_SUPPORTED:return "Operation not supported";
	default:                        return "Other error";
	}
}
/* ------------------------------------------------------------------ */
/* descriptors                                                        */
/* ------------------------------------------------------------------ */

static void synth_device_desc(struct libusb_device *dev)
{
	if (dev->have_desc)
		return;

	memset(&dev->desc, 0, sizeof(dev->desc));
	dev->desc.bLength = 18;
	dev->desc.bDescriptorType = LIBUSB_DT_DEVICE;
	dev->desc.bcdUSB = 0x0200;
	dev->desc.bDeviceClass = dev->inst.ident.dclass;
	dev->desc.bDeviceSubClass = dev->inst.ident.subclass;
	dev->desc.bDeviceProtocol = dev->inst.ident.protocol;
	dev->desc.bMaxPacketSize0 = 64;
	dev->desc.idVendor = dev->inst.ident.vendor;
	dev->desc.idProduct = dev->inst.ident.device;
	dev->desc.bcdDevice = 0x0100;
	dev->desc.bNumConfigurations = 1;
	dev->have_desc = 1;
}

static int read_device_desc(struct libusb_device *dev)
{
	unsigned char buf[18];
	int r;

	if (dev->udev == NULL)
		return -1;

	memset(buf, 0, sizeof(buf));
	r = usbd_descriptor(dev->udev, 0, USB_DESC_DEVICE, 0, 0, 0, buf, 18);
	if (r < 0)
		return -1;

	dev->desc.bLength = buf[0];
	dev->desc.bDescriptorType = buf[1];
	dev->desc.bcdUSB = (uint16_t)(buf[2] | (buf[3] << 8));
	dev->desc.bDeviceClass = buf[4];
	dev->desc.bDeviceSubClass = buf[5];
	dev->desc.bDeviceProtocol = buf[6];
	dev->desc.bMaxPacketSize0 = buf[7];
	dev->desc.idVendor = (uint16_t)(buf[8] | (buf[9] << 8));
	dev->desc.idProduct = (uint16_t)(buf[10] | (buf[11] << 8));
	dev->desc.bcdDevice = (uint16_t)(buf[12] | (buf[13] << 8));
	dev->desc.iManufacturer = buf[14];
	dev->desc.iProduct = buf[15];
	dev->desc.iSerialNumber = buf[16];
	dev->desc.bNumConfigurations = buf[17];
	dev->have_desc = 1;
	return 0;
}

/* count / fill helpers for the raw configuration descriptor */
struct cfg_counts {
	int niface;
	int nalt;
	int nep;
};

static int scan_config(const unsigned char *raw, int len, struct cfg_counts *c)
{
	int off = 0;

	memset(c, 0, sizeof(*c));
	while (off + 2 <= len) {
		int blen = raw[off];
		int btype = raw[off + 1];

		if (blen < 2 || off + blen > len)
			break;
		switch (btype) {
		case LIBUSB_DT_INTERFACE:
			c->niface++;
			c->nalt++;
			break;
		case LIBUSB_DT_ENDPOINT:
			c->nep++;
			break;
		default:
			break;
		}
		off += blen;
	}
	return 0;
}

static int parse_config(const unsigned char *raw, int len,
                        struct libusb_config_descriptor *cfg,
                        const struct cfg_counts *cc)
{
	struct libusb_interface *ifaces;
	struct libusb_interface_descriptor *alts;
	struct libusb_endpoint_descriptor *eps;
	int off = 0, ni = -1, na = -1, ne = -1;

	ifaces = (struct libusb_interface *)(cfg + 1);
	alts = (struct libusb_interface_descriptor *)(ifaces + cc->niface);
	eps = (struct libusb_endpoint_descriptor *)(alts + cc->nalt);

	cfg->bLength = raw[0];
	cfg->bDescriptorType = raw[1];
	cfg->wTotalLength = (uint16_t)(raw[2] | (raw[3] << 8));
	cfg->bNumInterfaces = raw[4];
	cfg->bConfigurationValue = raw[5];
	cfg->iConfiguration = raw[6];
	cfg->bmAttributes = raw[7];
	cfg->MaxPower = raw[8];
	cfg->interface = ifaces;
	cfg->extra = NULL;
	cfg->extra_length = 0;

	while (off + 2 <= len) {
		int blen = raw[off];
		int btype = raw[off + 1];

		if (blen < 2 || off + blen > len)
			break;

		if (btype == LIBUSB_DT_INTERFACE) {
			struct libusb_interface_descriptor *d;
			ni++;
			na++;
			ne = -1;
			ifaces[ni].altsetting = &alts[na];
			ifaces[ni].num_altsetting = 1;
			d = &alts[na];
			memset(d, 0, sizeof(*d));
			d->bLength = raw[off];
			d->bDescriptorType = raw[off + 1];
			d->bInterfaceNumber = raw[off + 2];
			d->bAlternateSetting = raw[off + 3];
			d->bNumEndpoints = raw[off + 4];
			d->bInterfaceClass = raw[off + 5];
			d->bInterfaceSubClass = raw[off + 6];
			d->bInterfaceProtocol = raw[off + 7];
			d->iInterface = raw[off + 8];
			d->endpoint = &eps[ne + 1];
			d->extra = NULL;
			d->extra_length = 0;
		} else if (btype == LIBUSB_DT_ENDPOINT) {
			struct libusb_endpoint_descriptor *e;
			ne++;
			if (ni >= 0 && ne >= 0) {
				e = &eps[ne];
				memset(e, 0, sizeof(*e));
				e->bLength = raw[off];
				e->bDescriptorType = raw[off + 1];
				e->bEndpointAddress = raw[off + 2];
				e->bmAttributes = raw[off + 3];
				e->wMaxPacketSize =
					(uint16_t)(raw[off + 4] | (raw[off + 5] << 8));
				e->bInterval = raw[off + 6];
				e->extra = NULL;
				e->extra_length = 0;
			}
		}
		off += blen;
	}
	return 0;
}

int libusb_get_device_descriptor(libusb_device *dev,
                                   struct libusb_device_descriptor *desc)
{
	if (dev == NULL || desc == NULL)
		return LIBUSB_ERROR_INVALID_PARAM;

	pthread_mutex_lock(&g_lock);
	if (dev->udev != NULL && !dev->have_desc)
		read_device_desc(dev);
	synth_device_desc(dev);
	*desc = dev->desc;
	pthread_mutex_unlock(&g_lock);
	return 0;
}

int libusb_get_config_descriptor(libusb_device *dev, uint8_t config_index,
                                   struct libusb_config_descriptor **config)
{
	struct libusb_context *ctx = &g_ctx;
	unsigned char hdr[9];
	unsigned char *raw;
	struct cfg_counts cc;
	struct libusb_config_descriptor *cfg;
	size_t total;
	int r, wtotal;

	if (dev == NULL || config == NULL)
		return LIBUSB_ERROR_INVALID_PARAM;
	*config = NULL;

	pthread_mutex_lock(&g_lock);
	if (dev->udev == NULL) {
		struct usbd_device *udev = NULL;
		r = usbd_attach(ctx->conn, &dev->inst, 0, &udev);
		if (r != 0) {
			pthread_mutex_unlock(&g_lock);
			return (r == EBUSY) ? LIBUSB_ERROR_BUSY
			                    : LIBUSB_ERROR_NO_DEVICE;
		}
		dev->udev = udev;
	}
	pthread_mutex_unlock(&g_lock);

	memset(hdr, 0, sizeof(hdr));
	r = usbd_descriptor(dev->udev, 0, USB_DESC_CONFIGURATION, 0,
	                    config_index, 0, hdr, 9);
	if (r < 0 || hdr[1] != LIBUSB_DT_CONFIG)
		return LIBUSB_ERROR_IO;

	wtotal = hdr[2] | (hdr[3] << 8);
	if (wtotal < 9 || wtotal > 4096)
		return LIBUSB_ERROR_IO;

	raw = (unsigned char *)malloc((size_t)wtotal);
	if (raw == NULL)
		return LIBUSB_ERROR_NO_MEM;

	memset(raw, 0, (size_t)wtotal);
	r = usbd_descriptor(dev->udev, 0, USB_DESC_CONFIGURATION, 0,
	                    config_index, 0, raw, (size_t)wtotal);
	if (r < 0) {
		free(raw);
		return LIBUSB_ERROR_IO;
	}

	scan_config(raw, wtotal, &cc);

	total = sizeof(struct libusb_config_descriptor)
	      + (size_t)cc.niface * sizeof(struct libusb_interface)
	      + (size_t)cc.nalt * sizeof(struct libusb_interface_descriptor)
	      + (size_t)cc.nep * sizeof(struct libusb_endpoint_descriptor);

	cfg = (struct libusb_config_descriptor *)calloc(1, total);
	if (cfg == NULL) {
		free(raw);
		return LIBUSB_ERROR_NO_MEM;
	}

	parse_config(raw, wtotal, cfg, &cc);
	free(raw);

	*config = cfg;
	return 0;
}

int libusb_get_active_config_descriptor(libusb_device *dev,
                                         struct libusb_config_descriptor **config)
{
	return libusb_get_config_descriptor(dev, 0, config);
}

void libusb_free_config_descriptor(struct libusb_config_descriptor *config)
{
	free(config);
}

/* ------------------------------------------------------------------ */
/* device list / refcounting                                          */
/* ------------------------------------------------------------------ */

ssize_t libusb_get_device_list(libusb_context *ctx, libusb_device ***list)
{
	struct libusb_context *c = ctx_of(ctx);
	libusb_device **arr;
	int i, n;

	if (list == NULL)
		return LIBUSB_ERROR_INVALID_PARAM;

	pthread_mutex_lock(&g_lock);
	n = c->ndevices;
	arr = (libusb_device **)calloc((size_t)n + 1, sizeof(*arr));
	if (arr == NULL) {
		pthread_mutex_unlock(&g_lock);
		return LIBUSB_ERROR_NO_MEM;
	}
	for (i = 0; i < n; i++) {
		arr[i] = c->devices[i];
		arr[i]->refcount++;
	}
	pthread_mutex_unlock(&g_lock);

	*list = arr;
	return n;
}

void libusb_free_device_list(libusb_device **list, int unref_devices)
{
	int i;

	if (list == NULL)
		return;
	if (unref_devices) {
		for (i = 0; list[i] != NULL; i++)
			libusb_unref_device(list[i]);
	}
	free(list);
}

libusb_device *libusb_ref_device(libusb_device *dev)
{
	if (dev != NULL) {
		pthread_mutex_lock(&g_lock);
		dev->refcount++;
		pthread_mutex_unlock(&g_lock);
	}
	return dev;
}

void libusb_unref_device(libusb_device *dev)
{
	if (dev == NULL)
		return;
	pthread_mutex_lock(&g_lock);
	if (dev->refcount > 0)
		dev->refcount--;
	pthread_mutex_unlock(&g_lock);
}

uint8_t libusb_get_bus_number(libusb_device *dev)
{
	return dev != NULL ? dev->inst.path : 0;
}

uint8_t libusb_get_device_address(libusb_device *dev)
{
	return dev != NULL ? dev->inst.devno : 0;
}

int libusb_get_device_speed(libusb_device *dev)
{
	(void)dev;
	return 3; /* LIBUSB_SPEED_HIGH */
}

int libusb_get_max_packet_size(libusb_device *dev, unsigned char endpoint)
{
	struct libusb_config_descriptor *cfg = NULL;
	int i, j, k, ret = LIBUSB_ERROR_NOT_FOUND;

	if (libusb_get_config_descriptor(dev, 0, &cfg) != 0)
		return LIBUSB_ERROR_NOT_FOUND;

	for (i = 0; i < cfg->bNumInterfaces && ret < 0; i++) {
		for (j = 0; j < cfg->interface[i].num_altsetting; j++) {
			const struct libusb_interface_descriptor *d =
				&cfg->interface[i].altsetting[j];
			for (k = 0; k < d->bNumEndpoints; k++) {
				if (d->endpoint[k].bEndpointAddress == endpoint) {
					ret = d->endpoint[k].wMaxPacketSize;
					break;
				}
			}
		}
	}

	libusb_free_config_descriptor(cfg);
	return ret;
}

/* ------------------------------------------------------------------ */
/* device handles                                                     */
/* ------------------------------------------------------------------ */

struct libusb_device_handle {
	struct libusb_device  *dev;
	struct usbd_device    *udev;
	struct usbd_pipe      *ep0;
	int                    claimed_iface;
	int                    config_value;
	int                    config_selected;
	struct usbd_pipe      *pipes[SHIM_MAX_ENDPOINTS];
};

int libusb_open(libusb_device *dev, libusb_device_handle **handle)
{
	struct libusb_context *ctx = &g_ctx;
	struct usbd_device *udev;
	struct libusb_device_handle *h;
	int r;

	if (dev == NULL || handle == NULL)
		return LIBUSB_ERROR_INVALID_PARAM;
	*handle = NULL;

	pthread_mutex_lock(&g_lock);
	udev = dev->udev;
	pthread_mutex_unlock(&g_lock);

	if (udev == NULL) {
		r = usbd_attach(ctx->conn, &dev->inst, 0, &udev);
		if (r != 0) {
			if (r == EBUSY)
				return LIBUSB_ERROR_BUSY;
			if (r == ENOENT || r == ENODEV || r == ESRCH)
				return LIBUSB_ERROR_NO_DEVICE;
			return LIBUSB_ERROR_ACCESS;
		}
		pthread_mutex_lock(&g_lock);
		if (dev->udev == NULL) {
			dev->udev = udev;
		} else {
			usbd_detach(udev);
			udev = dev->udev;
		}
		pthread_mutex_unlock(&g_lock);
	}

	h = (struct libusb_device_handle *)calloc(1, sizeof(*h));
	if (h == NULL)
		return LIBUSB_ERROR_NO_MEM;

	h->dev = dev;
	h->udev = udev;
	h->claimed_iface = -1;
	h->config_value = 1;

	pthread_mutex_lock(&g_lock);
	dev->open_count++;
	if (!dev->have_desc)
		read_device_desc(dev);
	pthread_mutex_unlock(&g_lock);

	*handle = h;
	return 0;
}

void libusb_close(libusb_device_handle *h)
{
	int i;

	if (h == NULL)
		return;

	if (h->ep0 != NULL) {
		usbd_close_pipe(h->ep0);
		h->ep0 = NULL;
	}
	for (i = 0; i < SHIM_MAX_ENDPOINTS; i++) {
		if (h->pipes[i] != NULL) {
			usbd_close_pipe(h->pipes[i]);
			h->pipes[i] = NULL;
		}
	}

	pthread_mutex_lock(&g_lock);
	if (h->dev != NULL) {
		if (h->dev->open_count > 0)
			h->dev->open_count--;
		if (h->dev->open_count == 0 && h->dev->udev != NULL) {
			usbd_detach(h->dev->udev);
			h->dev->udev = NULL;
		}
	}
	pthread_mutex_unlock(&g_lock);

	free(h);
}

libusb_device *libusb_get_device(libusb_device_handle *h)
{
	return h != NULL ? h->dev : NULL;
}

libusb_device_handle *libusb_open_device_with_vid_pid(libusb_context *ctx,
                                                        uint16_t vendor_id,
                                                        uint16_t product_id)
{
	libusb_device **list = NULL;
	libusb_device_handle *h = NULL;
	ssize_t n;
	int i;

	n = libusb_get_device_list(ctx, &list);
	if (n < 0)
		return NULL;

	for (i = 0; i < (int)n; i++) {
		struct libusb_device_descriptor d;
		if (libusb_get_device_descriptor(list[i], &d) != 0)
			continue;
		if (d.idVendor == vendor_id && d.idProduct == product_id) {
			if (libusb_open(list[i], &h) == 0)
				break;
			h = NULL;
		}
	}

	libusb_free_device_list(list, 1);
	return h;
}

int libusb_set_configuration(libusb_device_handle *h, int configuration)
{
	if (h == NULL)
		return LIBUSB_ERROR_INVALID_PARAM;
	if (usbd_select_config(h->udev, (uint8_t)configuration) < 0)
		return LIBUSB_ERROR_IO;
	h->config_value = configuration;
	h->config_selected = 1;
	return 0;
}

int libusb_claim_interface(libusb_device_handle *h, int interface_number)
{
	if (h == NULL)
		return LIBUSB_ERROR_INVALID_PARAM;

	/*
	 * io-usb has already configured the device during enumeration, so a
	 * select_config() here would be redundant.  Only select the interface
	 * (alternate 0) which the DDK needs before usbd_open_pipe().
	 */
	if (usbd_select_interface(h->udev, (uint8_t)interface_number, 0) < 0)
		return LIBUSB_ERROR_NOT_FOUND;

	h->claimed_iface = interface_number;
	return 0;
}

int libusb_release_interface(libusb_device_handle *h, int interface_number)
{
	if (h == NULL)
		return LIBUSB_ERROR_INVALID_PARAM;
	if (h->claimed_iface == interface_number)
		h->claimed_iface = -1;
	return 0;
}

int libusb_set_interface_alt_setting(libusb_device_handle *h,
                                       int interface_number, int alternate_setting)
{
	if (h == NULL)
		return LIBUSB_ERROR_INVALID_PARAM;
	if (usbd_select_interface(h->udev, (uint8_t)interface_number,
	                          (uint8_t)alternate_setting) < 0)
		return LIBUSB_ERROR_IO;
	return 0;
}

int libusb_clear_halt(libusb_device_handle *h, unsigned char endpoint)
{
	int idx;

	if (h == NULL)
		return LIBUSB_ERROR_INVALID_PARAM;
	idx = (endpoint & 0x0f) + ((endpoint & 0x80) ? 16 : 0);
	if (idx < 0 || idx >= SHIM_MAX_ENDPOINTS || h->pipes[idx] == NULL)
		return LIBUSB_ERROR_NOT_FOUND;
	if (usbd_reset_pipe(h->pipes[idx]) < 0)
		return LIBUSB_ERROR_IO;
	return 0;
}

int libusb_reset_device(libusb_device_handle *h)
{
	if (h == NULL)
		return LIBUSB_ERROR_INVALID_PARAM;
	if (usbd_reset_device(h->udev) < 0)
		return LIBUSB_ERROR_IO;
	return 0;
}

/* ------------------------------------------------------------------ */
/* pipes                                                              */
/* ------------------------------------------------------------------ */

static int pipe_index(unsigned char ep)
{
	return (ep & 0x0f) + ((ep & 0x80) ? 16 : 0);
}

/*
 * Build the DDK endpoint descriptor for `ep` from the raw configuration
 * descriptor.  Endpoint 0 is the default control pipe and is described
 * synthetically (the DDK only needs the max packet size).
 */
static int find_endpoint(struct libusb_device_handle *h, unsigned char ep,
                         usbd_descriptors_t *out)
{
	unsigned char hdr[9];
	unsigned char *raw;
	int wtotal, r, off;

	memset(out, 0, sizeof(*out));
	out->endpoint.bLength = sizeof(usbd_endpoint_descriptor_t);
	out->endpoint.bDescriptorType = USB_DESC_ENDPOINT;
	out->endpoint.bEndpointAddress = ep;

	if (ep == 0) {
		out->endpoint.bmAttributes = 0;
		out->endpoint.wMaxPacketSize = 64;
		return 0;
	}

	memset(hdr, 0, sizeof(hdr));
	r = usbd_descriptor(h->udev, 0, USB_DESC_CONFIGURATION, 0, 0, 0,
	                    hdr, sizeof(hdr));
	if (r < 0)
		return -1;

	wtotal = hdr[2] | (hdr[3] << 8);
	if (wtotal < 9 || wtotal > 4096)
		return -1;

	raw = (unsigned char *)malloc((size_t)wtotal);
	if (raw == NULL)
		return -1;
	memset(raw, 0, (size_t)wtotal);

	r = usbd_descriptor(h->udev, 0, USB_DESC_CONFIGURATION, 0, 0, 0,
	                    raw, (size_t)wtotal);
	if (r < 0) {
		free(raw);
		return -1;
	}

	off = 0;
	while (off + 2 <= wtotal) {
		int blen = raw[off];
		int btype = raw[off + 1];

		if (blen < 2 || off + blen > wtotal)
			break;
		if (btype == USB_DESC_ENDPOINT && blen >= 7 && raw[off + 2] == ep) {
			out->endpoint.bmAttributes = raw[off + 3];
			out->endpoint.wMaxPacketSize =
				(uint16_t)(raw[off + 4] | (raw[off + 5] << 8));
			out->endpoint.bInterval = raw[off + 6];
			free(raw);
			return 0;
		}
		off += blen;
	}

	free(raw);
	return -1;
}

static struct usbd_pipe *get_pipe(struct libusb_device_handle *h,
                                   unsigned char ep)
{
	int idx = pipe_index(ep);
	struct usbd_pipe *pipe;
	usbd_descriptors_t d;

	if (h == NULL || h->udev == NULL)
		return NULL;
	if (idx < 0 || idx >= SHIM_MAX_ENDPOINTS)
		return NULL;

	pthread_mutex_lock(&g_lock);
	pipe = h->pipes[idx];
	pthread_mutex_unlock(&g_lock);
	if (pipe != NULL)
		return pipe;

	if (find_endpoint(h, ep, &d) < 0)
		return NULL;
	if (usbd_open_pipe(h->udev, &d, &pipe) < 0)
		return NULL;

	pthread_mutex_lock(&g_lock);
	if (h->pipes[idx] == NULL) {
		h->pipes[idx] = pipe;
	} else {
		usbd_close_pipe(pipe);
		pipe = h->pipes[idx];
	}
	pthread_mutex_unlock(&g_lock);
	return pipe;
}

/* ------------------------------------------------------------------ */
/* URB completion                                                     */
/* ------------------------------------------------------------------ */

static void shim_urb_cb(struct usbd_urb *urb, struct usbd_pipe *pipe,
                        void *handle)
{
	struct shim_xfer *x = (struct shim_xfer *)handle;
	_Uint32t status = 0, len = 0;

	(void)pipe;

	usbd_urb_status(urb, &status, &len);
	x->urb_status = (int)status;
	x->urb_len = (int)len;

	pthread_mutex_lock(&g_lock);
	x->done = 1;
	if (!x->sync)
		completion_push(&g_ctx, x);
	pthread_cond_broadcast(&g_cond);
	pthread_mutex_unlock(&g_lock);
}

static libusb_transfer_status map_status(int st, int cancelled)
{
	if (cancelled)
		return LIBUSB_TRANSFER_CANCELLED;
	if (st & USBD_STATUS_TIMEOUT)
		return LIBUSB_TRANSFER_TIMED_OUT;
	if (st & USBD_STATUS_ABORTED)
		return LIBUSB_TRANSFER_CANCELLED;
	if (st & USBD_STATUS_CMP_ERR) {
		if ((st & USBD_USB_STATUS_MASK) == USBD_STATUS_STALL)
			return LIBUSB_TRANSFER_STALL;
		return LIBUSB_TRANSFER_ERROR;
	}
	if (st & USBD_STATUS_CMP)
		return LIBUSB_TRANSFER_COMPLETED;
	return LIBUSB_TRANSFER_ERROR;
}

/* ------------------------------------------------------------------ */
/* transfer API                                                       */
/* ------------------------------------------------------------------ */

struct libusb_transfer *libusb_alloc_transfer(int iso_packets)
{
	struct libusb_transfer *t;
	size_t sz = sizeof(struct libusb_transfer);

	if (iso_packets < 0)
		return NULL;
	if (iso_packets > 0)
		sz += (size_t)(iso_packets - 1) *
		      sizeof(struct libusb_iso_packet_descriptor);
	sz += sizeof(struct shim_xfer);

	t = (struct libusb_transfer *)calloc(1, sz);
	if (t == NULL)
		return NULL;
	t->num_iso_packets = iso_packets;
	return t;
}

void libusb_free_transfer(struct libusb_transfer *t)
{
	if (t == NULL)
		return;
	if (t->flags & LIBUSB_TRANSFER_FREE_BUFFER)
		free(t->buffer);
	free(t);
}

void libusb_fill_control_setup(unsigned char *buffer, uint8_t bmRequestType,
                                uint8_t bRequest, uint16_t wValue,
                                uint16_t wIndex, uint16_t wLength)
{
	buffer[0] = bmRequestType;
	buffer[1] = bRequest;
	buffer[2] = (unsigned char)(wValue & 0xff);
	buffer[3] = (unsigned char)(wValue >> 8);
	buffer[4] = (unsigned char)(wIndex & 0xff);
	buffer[5] = (unsigned char)(wIndex >> 8);
	buffer[6] = (unsigned char)(wLength & 0xff);
	buffer[7] = (unsigned char)(wLength >> 8);
}

void libusb_fill_control_transfer(struct libusb_transfer *t,
                                   libusb_device_handle *h,
                                   unsigned char *buffer,
                                   libusb_transfer_cb_fn callback,
                                   void *user_data, unsigned int timeout)
{
	t->dev_handle = h;
	t->endpoint = 0;
	t->type = LIBUSB_TRANSFER_TYPE_CONTROL;
	t->timeout = timeout;
	t->buffer = buffer;
	t->length = (int)(LIBUSB_CONTROL_SETUP_SIZE +
	                  ((struct libusb_control_setup *)buffer)->wLength);
	t->callback = callback;
	t->user_data = user_data;
	t->flags = 0;
	t->actual_length = 0;
	t->status = LIBUSB_TRANSFER_COMPLETED;
}

void libusb_fill_bulk_transfer(struct libusb_transfer *t,
                                libusb_device_handle *h,
                                unsigned char endpoint, unsigned char *buffer,
                                int length, libusb_transfer_cb_fn callback,
                                void *user_data, unsigned int timeout)
{
	t->dev_handle = h;
	t->endpoint = endpoint;
	t->type = LIBUSB_TRANSFER_TYPE_BULK;
	t->timeout = timeout;
	t->buffer = buffer;
	t->length = length;
	t->callback = callback;
	t->user_data = user_data;
	t->flags = 0;
	t->actual_length = 0;
	t->status = LIBUSB_TRANSFER_COMPLETED;
}

void libusb_fill_interrupt_transfer(struct libusb_transfer *t,
                                     libusb_device_handle *h,
                                     unsigned char endpoint,
                                     unsigned char *buffer, int length,
                                     libusb_transfer_cb_fn callback,
                                     void *user_data, unsigned int timeout)
{
	t->dev_handle = h;
	t->endpoint = endpoint;
	t->type = LIBUSB_TRANSFER_TYPE_INTERRUPT;
	t->timeout = timeout;
	t->buffer = buffer;
	t->length = length;
	t->callback = callback;
	t->user_data = user_data;
	t->flags = 0;
	t->actual_length = 0;
	t->status = LIBUSB_TRANSFER_COMPLETED;
}

int libusb_submit_transfer(struct libusb_transfer *t)
{
	struct libusb_device_handle *h;
	struct shim_xfer *x;
	struct usbd_pipe *pipe;
	struct usbd_urb *urb;
	_Uint32t flags;
	int r;

	if (t == NULL || t->dev_handle == NULL || t->buffer == NULL)
		return LIBUSB_ERROR_INVALID_PARAM;

	h = t->dev_handle;
	x = xfer_priv(t);

	pthread_mutex_lock(&g_lock);
	if (x->submitted) {
		pthread_mutex_unlock(&g_lock);
		return LIBUSB_ERROR_BUSY;
	}
	pthread_mutex_unlock(&g_lock);

	pipe = get_pipe(h, t->endpoint);
	if (pipe == NULL)
		return LIBUSB_ERROR_NOT_FOUND;

	urb = usbd_alloc_urb(NULL);
	if (urb == NULL)
		return LIBUSB_ERROR_NO_MEM;

	x->urb = urb;
	x->pipe = pipe;
	x->t = t;
	x->done = 0;
	x->sync = 0;
	x->urb_status = 0;
	x->urb_len = 0;
	x->cancelled = 0;
	x->next = NULL;

	switch (t->type) {
	case LIBUSB_TRANSFER_TYPE_CONTROL: {
		struct libusb_control_setup *s =
			(struct libusb_control_setup *)t->buffer;
		unsigned char *payload = t->buffer + LIBUSB_CONTROL_SETUP_SIZE;
		_Uint32t plen = s->wLength;

		flags = (s->bmRequestType & 0x80) ? URB_DIR_IN : URB_DIR_OUT;
		flags |= URB_SHORT_XFER_OK;
		r = usbd_setup_vendor(urb, flags, s->bRequest,
		                      (uint16_t)s->bmRequestType, s->wValue,
		                      s->wIndex, plen ? payload : NULL, plen);
		break;
	}
	case LIBUSB_TRANSFER_TYPE_BULK:
		flags = (t->endpoint & 0x80) ? URB_DIR_IN : URB_DIR_OUT;
		flags |= URB_SHORT_XFER_OK;
		r = usbd_setup_bulk(urb, flags, t->buffer, (_Uint32t)t->length);
		break;
	case LIBUSB_TRANSFER_TYPE_INTERRUPT:
		flags = (t->endpoint & 0x80) ? URB_DIR_IN : URB_DIR_OUT;
		flags |= URB_SHORT_XFER_OK;
		r = usbd_setup_interrupt(urb, flags, t->buffer, (_Uint32t)t->length);
		break;
	default:
		usbd_free_urb(urb);
		x->urb = NULL;
		return LIBUSB_ERROR_NOT_SUPPORTED;
	}

	if (r < 0) {
		usbd_free_urb(urb);
		x->urb = NULL;
		return LIBUSB_ERROR_IO;
	}

	pthread_mutex_lock(&g_lock);
	x->submitted = 1;
	pthread_mutex_unlock(&g_lock);

	r = usbd_io(urb, pipe, shim_urb_cb, x, (_Uint32t)t->timeout);
	if (r < 0) {
		pthread_mutex_lock(&g_lock);
		x->submitted = 0;
		pthread_mutex_unlock(&g_lock);
		usbd_free_urb(urb);
		x->urb = NULL;
		return LIBUSB_ERROR_IO;
	}

	return 0;
}

int libusb_cancel_transfer(struct libusb_transfer *t)
{
	struct shim_xfer *x;

	if (t == NULL)
		return LIBUSB_ERROR_INVALID_PARAM;
	x = xfer_priv(t);
	if (!x->submitted || x->pipe == NULL)
		return LIBUSB_ERROR_NOT_FOUND;

	x->cancelled = 1;
	if (usbd_abort_pipe(x->pipe) < 0)
		return LIBUSB_ERROR_IO;
	return 0;
}

int libusb_handle_events_timeout(libusb_context *ctx, struct timeval *tv)
{
	struct libusb_context *c = ctx_of(ctx);
	struct shim_xfer *x;
	struct timespec ts;
	int rc = 0;

	pthread_mutex_lock(&g_lock);
	x = completion_pop(c);
	if (x == NULL) {
		if (tv != NULL) {
			struct timeval now;
			gettimeofday(&now, NULL);
			ts.tv_sec = now.tv_sec + tv->tv_sec;
			ts.tv_nsec = (long)now.tv_usec * 1000L +
			             (long)tv->tv_usec * 1000L;
			if (ts.tv_nsec >= 1000000000L) {
				ts.tv_sec++;
				ts.tv_nsec -= 1000000000L;
			}
			rc = pthread_cond_timedwait(&g_cond, &g_lock, &ts);
		} else {
			rc = pthread_cond_wait(&g_cond, &g_lock);
		}
		x = completion_pop(c);
	}
	pthread_mutex_unlock(&g_lock);

	if (x != NULL) {
		struct libusb_transfer *t = x->t;

		x->submitted = 0;
		t->status = map_status(x->urb_status, x->cancelled);
		t->actual_length = x->urb_len;
		if (t->type == LIBUSB_TRANSFER_TYPE_CONTROL)
			t->actual_length += (int)LIBUSB_CONTROL_SETUP_SIZE;

		if (x->urb != NULL) {
			usbd_free_urb(x->urb);
			x->urb = NULL;
		}

		if (t->callback != NULL)
			t->callback(t);
		if (t->flags & LIBUSB_TRANSFER_FREE_TRANSFER)
			libusb_free_transfer(t);
	}

	(void)rc;
	return 0;
}

int libusb_handle_events(libusb_context *ctx)
{
	struct timeval tv;

	tv.tv_sec = 0;
	tv.tv_usec = 100000;
	return libusb_handle_events_timeout(ctx, &tv);
}

/* ------------------------------------------------------------------ */
/* synchronous helpers                                                */
/* ------------------------------------------------------------------ */

static int sync_wait(struct shim_xfer *x)
{
	pthread_mutex_lock(&g_lock);
	while (!x->done)
		pthread_cond_wait(&g_cond, &g_lock);
	pthread_mutex_unlock(&g_lock);
	return 0;
}

int libusb_control_transfer(libusb_device_handle *h, uint8_t bmRequestType,
                            uint8_t bRequest, uint16_t wValue,
                            uint16_t wIndex, unsigned char *data,
                            uint16_t wLength, unsigned int timeout)
{
	struct usbd_pipe *pipe;
	struct usbd_urb *urb;
	struct shim_xfer x;
	_Uint32t flags;
	int r;

	if (h == NULL)
		return LIBUSB_ERROR_INVALID_PARAM;

	pipe = get_pipe(h, 0);
	if (pipe == NULL)
		return LIBUSB_ERROR_NOT_FOUND;

	urb = usbd_alloc_urb(NULL);
	if (urb == NULL)
		return LIBUSB_ERROR_NO_MEM;

	flags = (bmRequestType & 0x80) ? URB_DIR_IN : URB_DIR_OUT;
	flags |= URB_SHORT_XFER_OK;
	r = usbd_setup_vendor(urb, flags, bRequest, (uint16_t)bmRequestType,
	                      wValue, wIndex, wLength ? data : NULL,
	                      (_Uint32t)wLength);
	if (r < 0) {
		usbd_free_urb(urb);
		return LIBUSB_ERROR_IO;
	}

	memset(&x, 0, sizeof(x));
	x.urb = urb;
	x.pipe = pipe;
	x.sync = 1;

	r = usbd_io(urb, pipe, shim_urb_cb, &x, (_Uint32t)timeout);
	if (r < 0) {
		usbd_free_urb(urb);
		return LIBUSB_ERROR_IO;
	}

	sync_wait(&x);
	usbd_free_urb(urb);

	if (map_status(x.urb_status, 0) != LIBUSB_TRANSFER_COMPLETED)
		return LIBUSB_ERROR_IO;
	return x.urb_len;
}

static int sync_bulk_like(libusb_device_handle *h, unsigned char endpoint,
                          unsigned char *data, int length, int *actual_length,
                          unsigned int timeout, int interrupt)
{
	struct usbd_pipe *pipe;
	struct usbd_urb *urb;
	struct shim_xfer x;
	_Uint32t flags;
	int r;

	if (h == NULL || data == NULL)
		return LIBUSB_ERROR_INVALID_PARAM;

	pipe = get_pipe(h, endpoint);
	if (pipe == NULL)
		return LIBUSB_ERROR_NOT_FOUND;

	urb = usbd_alloc_urb(NULL);
	if (urb == NULL)
		return LIBUSB_ERROR_NO_MEM;

	flags = (endpoint & 0x80) ? URB_DIR_IN : URB_DIR_OUT;
	flags |= URB_SHORT_XFER_OK;
	if (interrupt)
		r = usbd_setup_interrupt(urb, flags, data, (_Uint32t)length);
	else
		r = usbd_setup_bulk(urb, flags, data, (_Uint32t)length);
	if (r < 0) {
		usbd_free_urb(urb);
		return LIBUSB_ERROR_IO;
	}

	memset(&x, 0, sizeof(x));
	x.urb = urb;
	x.pipe = pipe;
	x.sync = 1;

	r = usbd_io(urb, pipe, shim_urb_cb, &x, (_Uint32t)timeout);
	if (r < 0) {
		usbd_free_urb(urb);
		return LIBUSB_ERROR_IO;
	}

	sync_wait(&x);
	usbd_free_urb(urb);

	if (actual_length != NULL)
		*actual_length = x.urb_len;
	if (map_status(x.urb_status, 0) != LIBUSB_TRANSFER_COMPLETED)
		return LIBUSB_ERROR_IO;
	return 0;
}

int libusb_bulk_transfer(libusb_device_handle *h, unsigned char endpoint,
                         unsigned char *data, int length, int *actual_length,
                         unsigned int timeout)
{
	return sync_bulk_like(h, endpoint, data, length, actual_length,
	                       timeout, 0);
}

int libusb_interrupt_transfer(libusb_device_handle *h,
                              unsigned char endpoint, unsigned char *data,
                              int length, int *actual_length,
                              unsigned int timeout)
{
	return sync_bulk_like(h, endpoint, data, length, actual_length,
	                       timeout, 1);
}

/* ------------------------------------------------------------------ */
/* hotplug                                                            */
/* ------------------------------------------------------------------ */

int libusb_hotplug_register_callback(libusb_context *ctx,
                                      libusb_hotplug_event events,
                                      libusb_hotplug_flag flags,
                                      int vendor_id, int product_id,
                                      int dev_class,
                                      libusb_hotplug_callback_fn cb_fn,
                                      void *user_data,
                                      libusb_hotplug_callback_handle *handle)
{
	struct libusb_context *c = ctx_of(ctx);
	struct shim_hotplug *hp = NULL;
	struct libusb_device *snap[SHIM_MAX_DEVICES];
	int nsnap = 0, i;

	if (cb_fn == NULL)
		return LIBUSB_ERROR_INVALID_PARAM;

	if (!c->inited) {
		if (libusb_init(NULL) != 0)
			return LIBUSB_ERROR_OTHER;
	}

	pthread_mutex_lock(&g_lock);
	for (i = 0; i < SHIM_MAX_HOTPLUG; i++) {
		if (!c->hotplug[i].in_use) {
			hp = &c->hotplug[i];
			break;
		}
	}
	if (hp == NULL) {
		pthread_mutex_unlock(&g_lock);
		return LIBUSB_ERROR_NO_MEM;
	}

	memset(hp, 0, sizeof(*hp));
	hp->in_use = 1;
	hp->handle = c->next_handle++;
	hp->events = events;
	hp->vendor_id = vendor_id;
	hp->product_id = product_id;
	hp->dev_class = dev_class;
	hp->cb_fn = cb_fn;
	hp->user_data = user_data;
	if (i >= c->nhotplug)
		c->nhotplug = i + 1;

	if (flags & LIBUSB_HOTPLUG_ENUMERATE) {
		for (i = 0; i < c->ndevices && nsnap < SHIM_MAX_DEVICES; i++) {
			struct libusb_device *d = c->devices[i];

			if (vendor_id != LIBUSB_HOTPLUG_MATCH_ANY &&
			    vendor_id != (int)d->inst.ident.vendor)
				continue;
			if (product_id != LIBUSB_HOTPLUG_MATCH_ANY &&
			    product_id != (int)d->inst.ident.device)
				continue;
			if (dev_class != LIBUSB_HOTPLUG_MATCH_ANY &&
			    dev_class != (int)d->inst.ident.dclass)
				continue;
			snap[nsnap++] = d;
		}
	}
	pthread_mutex_unlock(&g_lock);

	if (handle != NULL)
		*handle = hp->handle;

	for (i = 0; i < nsnap; i++)
		cb_fn(c, snap[i], LIBUSB_HOTPLUG_EVENT_DEVICE_ARRIVED, user_data);

	return 0;
}

void libusb_hotplug_deregister_callback(libusb_context *ctx,
                                         libusb_hotplug_callback_handle handle)
{
	struct libusb_context *c = ctx_of(ctx);
	int i;

	pthread_mutex_lock(&g_lock);
	for (i = 0; i < c->nhotplug; i++) {
		if (c->hotplug[i].in_use && c->hotplug[i].handle == handle) {
			c->hotplug[i].in_use = 0;
			break;
		}
	}
	pthread_mutex_unlock(&g_lock);
}
