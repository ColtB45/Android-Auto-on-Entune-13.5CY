/*
 * libusb.h - minimal libusb-1.0 compatible API for QNX 6.5 (libusbdi.so.2)
 *
 * Only the surface actually used by aasdk (and a few sync helpers) is
 * provided.  Struct layouts follow real libusb 1.0 so that code compiled
 * against the real header links and runs unchanged.
 */
#ifndef LIBUSB_H
#define LIBUSB_H

#include <stdint.h>
#include <sys/types.h>
#include <sys/time.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LIBUSB_CALL

typedef struct libusb_context       libusb_context;
typedef struct libusb_device        libusb_device;
typedef struct libusb_device_handle libusb_device_handle;

typedef enum libusb_error {
	LIBUSB_SUCCESS = 0,
	LIBUSB_ERROR_IO = -1,
	LIBUSB_ERROR_INVALID_PARAM = -2,
	LIBUSB_ERROR_ACCESS = -3,
	LIBUSB_ERROR_NO_DEVICE = -4,
	LIBUSB_ERROR_NOT_FOUND = -5,
	LIBUSB_ERROR_BUSY = -6,
	LIBUSB_ERROR_TIMEOUT = -7,
	LIBUSB_ERROR_OVERFLOW = -8,
	LIBUSB_ERROR_PIPE = -9,
	LIBUSB_ERROR_INTERRUPTED = -10,
	LIBUSB_ERROR_NO_MEM = -11,
	LIBUSB_ERROR_NOT_SUPPORTED = -12,
	LIBUSB_ERROR_OTHER = -99
} libusb_error;

typedef enum libusb_transfer_status {
	LIBUSB_TRANSFER_COMPLETED = 0,
	LIBUSB_TRANSFER_ERROR = 1,
	LIBUSB_TRANSFER_TIMED_OUT = 2,
	LIBUSB_TRANSFER_CANCELLED = 3,
	LIBUSB_TRANSFER_STALL = 4,
	LIBUSB_TRANSFER_NO_DEVICE = 5,
	LIBUSB_TRANSFER_OVERFLOW = 6
} libusb_transfer_status;

typedef enum libusb_transfer_flags {
	LIBUSB_TRANSFER_SHORT_NOT_OK = 1 << 0,
	LIBUSB_TRANSFER_FREE_BUFFER = 1 << 1,
	LIBUSB_TRANSFER_FREE_TRANSFER = 1 << 2,
	LIBUSB_TRANSFER_ADD_ZERO_PACKET = 1 << 3
} libusb_transfer_flags;

typedef enum libusb_transfer_type {
	LIBUSB_TRANSFER_TYPE_CONTROL = 0,
	LIBUSB_TRANSFER_TYPE_ISOCHRONOUS = 1,
	LIBUSB_TRANSFER_TYPE_BULK = 2,
	LIBUSB_TRANSFER_TYPE_INTERRUPT = 3,
	LIBUSB_TRANSFER_TYPE_BULK_STREAM = 4
} libusb_transfer_type;

typedef enum libusb_hotplug_event {
	LIBUSB_HOTPLUG_EVENT_DEVICE_ARRIVED = 0x01,
	LIBUSB_HOTPLUG_EVENT_DEVICE_LEFT = 0x02
} libusb_hotplug_event;

typedef enum libusb_hotplug_flag {
	LIBUSB_HOTPLUG_ENUMERATE = 1 << 0,
	LIBUSB_HOTPLUG_NO_FLAGS = 0
} libusb_hotplug_flag;

#define LIBUSB_HOTPLUG_MATCH_ANY -1

typedef int libusb_hotplug_callback_handle;

struct libusb_device_descriptor {
	uint8_t  bLength;
	uint8_t  bDescriptorType;
	uint16_t bcdUSB;
	uint8_t  bDeviceClass;
	uint8_t  bDeviceSubClass;
	uint8_t  bDeviceProtocol;
	uint8_t  bMaxPacketSize0;
	uint16_t idVendor;
	uint16_t idProduct;
	uint16_t bcdDevice;
	uint8_t  iManufacturer;
	uint8_t  iProduct;
	uint8_t  iSerialNumber;
	uint8_t  bNumConfigurations;
};

struct libusb_endpoint_descriptor {
	uint8_t  bLength;
	uint8_t  bDescriptorType;
	uint8_t  bEndpointAddress;
	uint8_t  bmAttributes;
	uint16_t wMaxPacketSize;
	uint8_t  bInterval;
	uint8_t  bRefresh;
	uint8_t  bSynchAddress;
	const unsigned char *extra;
	int extra_length;
};

struct libusb_interface_descriptor {
	uint8_t  bLength;
	uint8_t  bDescriptorType;
	uint8_t  bInterfaceNumber;
	uint8_t  bAlternateSetting;
	uint8_t  bNumEndpoints;
	uint8_t  bInterfaceClass;
	uint8_t  bInterfaceSubClass;
	uint8_t  bInterfaceProtocol;
	uint8_t  iInterface;
	const struct libusb_endpoint_descriptor *endpoint;
	const unsigned char *extra;
	int extra_length;
};

struct libusb_interface {
	const struct libusb_interface_descriptor *altsetting;
	int num_altsetting;
};

struct libusb_config_descriptor {
	uint8_t  bLength;
	uint8_t  bDescriptorType;
	uint16_t wTotalLength;
	uint8_t  bNumInterfaces;
	uint8_t  bConfigurationValue;
	uint8_t  iConfiguration;
	uint8_t  bmAttributes;
	uint8_t  MaxPower;
	const struct libusb_interface *interface;
	const unsigned char *extra;
	int extra_length;
};

struct libusb_iso_packet_descriptor {
	unsigned int length;
	unsigned int actual_length;
	libusb_transfer_status status;
};

struct libusb_transfer;

typedef void (LIBUSB_CALL *libusb_transfer_cb_fn)(struct libusb_transfer *transfer);

struct libusb_transfer {
	libusb_device_handle *dev_handle;
	uint8_t  flags;
	unsigned char endpoint;
	unsigned char type;
	unsigned int timeout;
	libusb_transfer_status status;
	int length;
	int actual_length;
	libusb_transfer_cb_fn callback;
	void *user_data;
	unsigned char *buffer;
	int num_iso_packets;
	struct libusb_iso_packet_descriptor iso_packet_desc[1];
};

typedef int (LIBUSB_CALL *libusb_hotplug_callback_fn)(libusb_context *ctx,
                                                       libusb_device *dev,
                                                       libusb_hotplug_event event,
                                                       void *user_data);

/* control setup block that precedes control transfer data */
struct libusb_control_setup {
	uint8_t  bmRequestType;
	uint8_t  bRequest;
	uint16_t wValue;
	uint16_t wIndex;
	uint16_t wLength;
} __attribute__((packed));

#define LIBUSB_CONTROL_SETUP_SIZE (sizeof(struct libusb_control_setup))

#define LIBUSB_ENDPOINT_DIR_MASK    0x80
#define LIBUSB_ENDPOINT_IN          0x80
#define LIBUSB_ENDPOINT_OUT         0x00
#define LIBUSB_TRANSFER_TYPE_MASK   0x03

#define LIBUSB_REQUEST_TYPE_STANDARD (0x00 << 5)
#define LIBUSB_REQUEST_TYPE_CLASS    (0x01 << 5)
#define LIBUSB_REQUEST_TYPE_VENDOR   (0x02 << 5)
#define LIBUSB_REQUEST_TYPE_RESERVED (0x03 << 5)

#define LIBUSB_RECIPIENT_DEVICE    (0x00 << 0)
#define LIBUSB_RECIPIENT_INTERFACE (0x01 << 0)
#define LIBUSB_RECIPIENT_ENDPOINT  (0x02 << 0)
#define LIBUSB_RECIPIENT_OTHER     (0x03 << 0)

#define LIBUSB_DT_DEVICE        0x01
#define LIBUSB_DT_CONFIG        0x02
#define LIBUSB_DT_STRING        0x03
#define LIBUSB_DT_INTERFACE     0x04
#define LIBUSB_DT_ENDPOINT      0x05
#define LIBUSB_DT_INTERFACE_ASSOCIATION 0x0b

#define LIBUSB_TRANSFER_ISO_PACKETS_MAX 0

/* ------------------------------------------------------------------ */
/* core                                                               */
/* ------------------------------------------------------------------ */
int  libusb_init(libusb_context **ctx);
void libusb_exit(libusb_context *ctx);
void libusb_set_debug(libusb_context *ctx, int level);
int  libusb_set_option(libusb_context *ctx, int option, ...);
const char *libusb_error_name(int errcode);
const char *libusb_strerror(int errcode);

ssize_t libusb_get_device_list(libusb_context *ctx, libusb_device ***list);
void    libusb_free_device_list(libusb_device **list, int unref_devices);
uint8_t libusb_get_bus_number(libusb_device *dev);
uint8_t libusb_get_device_address(libusb_device *dev);
int     libusb_get_device_speed(libusb_device *dev);
int     libusb_get_max_packet_size(libusb_device *dev, unsigned char endpoint);

libusb_device *libusb_ref_device(libusb_device *dev);
void           libusb_unref_device(libusb_device *dev);

int libusb_get_device_descriptor(libusb_device *dev,
                                  struct libusb_device_descriptor *desc);
int libusb_get_config_descriptor(libusb_device *dev, uint8_t config_index,
                                  struct libusb_config_descriptor **config);
int libusb_get_active_config_descriptor(libusb_device *dev,
                                         struct libusb_config_descriptor **config);
void libusb_free_config_descriptor(struct libusb_config_descriptor *config);

int  libusb_open(libusb_device *dev, libusb_device_handle **handle);
void libusb_close(libusb_device_handle *dev_handle);
libusb_device *libusb_get_device(libusb_device_handle *dev_handle);
libusb_device_handle *libusb_open_device_with_vid_pid(libusb_context *ctx,
                                                       uint16_t vendor_id,
                                                       uint16_t product_id);

int libusb_set_configuration(libusb_device_handle *dev_handle, int configuration);
int libusb_claim_interface(libusb_device_handle *dev_handle, int interface_number);
int libusb_release_interface(libusb_device_handle *dev_handle, int interface_number);
int libusb_set_interface_alt_setting(libusb_device_handle *dev_handle,
                                      int interface_number, int alternate_setting);
int libusb_clear_halt(libusb_device_handle *dev_handle, unsigned char endpoint);
int libusb_reset_device(libusb_device_handle *dev_handle);
int libusb_device_is_removed(libusb_device *dev);

/* ------------------------------------------------------------------ */
/* transfers                                                          */
/* ------------------------------------------------------------------ */
struct libusb_transfer *libusb_alloc_transfer(int iso_packets);
int  libusb_submit_transfer(struct libusb_transfer *transfer);
int  libusb_cancel_transfer(struct libusb_transfer *transfer);
void libusb_free_transfer(struct libusb_transfer *transfer);
int  libusb_handle_events(libusb_context *ctx);
int  libusb_handle_events_timeout(libusb_context *ctx, struct timeval *tv);

void libusb_fill_control_setup(unsigned char *buffer, uint8_t bmRequestType,
                                uint8_t bRequest, uint16_t wValue,
                                uint16_t wIndex, uint16_t wLength);
void libusb_fill_control_transfer(struct libusb_transfer *transfer,
                                   libusb_device_handle *dev_handle,
                                   unsigned char *buffer,
                                   libusb_transfer_cb_fn callback,
                                   void *user_data, unsigned int timeout);
void libusb_fill_bulk_transfer(struct libusb_transfer *transfer,
                                libusb_device_handle *dev_handle,
                                unsigned char endpoint, unsigned char *buffer,
                                int length, libusb_transfer_cb_fn callback,
                                void *user_data, unsigned int timeout);
void libusb_fill_interrupt_transfer(struct libusb_transfer *transfer,
                                     libusb_device_handle *dev_handle,
                                     unsigned char endpoint,
                                     unsigned char *buffer, int length,
                                     libusb_transfer_cb_fn callback,
                                     void *user_data, unsigned int timeout);

/* synchronous helpers */
int libusb_control_transfer(libusb_device_handle *dev_handle,
                             uint8_t bmRequestType, uint8_t bRequest,
                             uint16_t wValue, uint16_t wIndex,
                             unsigned char *data, uint16_t wLength,
                             unsigned int timeout);
int libusb_bulk_transfer(libusb_device_handle *dev_handle,
                          unsigned char endpoint, unsigned char *data,
                          int length, int *actual_length,
                          unsigned int timeout);
int libusb_interrupt_transfer(libusb_device_handle *dev_handle,
                               unsigned char endpoint, unsigned char *data,
                               int length, int *actual_length,
                               unsigned int timeout);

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
                                      libusb_hotplug_callback_handle *handle);
void libusb_hotplug_deregister_callback(libusb_context *ctx,
                                         libusb_hotplug_callback_handle handle);

#ifdef __cplusplus
}
#endif

#endif /* LIBUSB_H */