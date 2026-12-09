// SPDX-License-Identifier: GPL-2.0-or-later

#ifndef OPTICBOOK4800_TEST_E1_LIBUSB_H
#define OPTICBOOK4800_TEST_E1_LIBUSB_H
enum { LIBUSB_ERROR_ACCESS = -3, LIBUSB_ERROR_BUSY = -6 };
#include <stdint.h>
#include <sys/types.h>
#ifdef __cplusplus
extern "C" {
#endif
struct libusb_context;
struct libusb_device;
struct libusb_device_handle;
typedef struct libusb_context libusb_context;
typedef struct libusb_device libusb_device;
typedef struct libusb_device_handle libusb_device_handle;
struct libusb_device_descriptor {
    uint8_t bLength, bDescriptorType;
    uint16_t bcdUSB;
    uint8_t bDeviceClass, bDeviceSubClass, bDeviceProtocol, bMaxPacketSize0;
    uint16_t idVendor, idProduct, bcdDevice;
    uint8_t iManufacturer, iProduct, iSerialNumber, bNumConfigurations;
};
struct libusb_interface_descriptor {
    uint8_t bLength, bDescriptorType, bInterfaceNumber, bAlternateSetting;
    uint8_t bNumEndpoints, bInterfaceClass, bInterfaceSubClass, bInterfaceProtocol, iInterface;
};
struct libusb_interface { const struct libusb_interface_descriptor* altsetting; int num_altsetting; };
struct libusb_config_descriptor {
    uint8_t bLength, bDescriptorType;
    uint16_t wTotalLength;
    uint8_t bNumInterfaces, bConfigurationValue, iConfiguration, bmAttributes, MaxPower;
    const struct libusb_interface* interface;
};
/* Same layout as libusb's: the backend reads the version for the environment banner. */
struct libusb_version {
    const uint16_t major, minor, micro, nano;
    const char* rc;
    const char* describe;
};
const struct libusb_version* libusb_get_version(void);
int libusb_init(libusb_context**);
void libusb_exit(libusb_context*);
ssize_t libusb_get_device_list(libusb_context*, libusb_device***);
void libusb_free_device_list(libusb_device**, int);
int libusb_get_device_descriptor(libusb_device*, struct libusb_device_descriptor*);
uint8_t libusb_get_bus_number(libusb_device*);
uint8_t libusb_get_device_address(libusb_device*);
int libusb_open(libusb_device*, libusb_device_handle**);
void libusb_close(libusb_device_handle*);
int libusb_get_active_config_descriptor(libusb_device*, struct libusb_config_descriptor**);
void libusb_free_config_descriptor(struct libusb_config_descriptor*);
int libusb_kernel_driver_active(libusb_device_handle*, int);
int libusb_claim_interface(libusb_device_handle*, int);
int libusb_release_interface(libusb_device_handle*, int);
int libusb_control_transfer(libusb_device_handle*, uint8_t, uint8_t,
                            uint16_t, uint16_t, unsigned char*, uint16_t, unsigned int);
int libusb_bulk_transfer(libusb_device_handle*, unsigned char, unsigned char*,
                         int, int*, unsigned int);
int libusb_interrupt_transfer(libusb_device_handle*, unsigned char, unsigned char*,
                              int, int*, unsigned int);
#ifdef __cplusplus
}
#endif
#endif
