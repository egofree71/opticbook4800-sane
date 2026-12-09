// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Failing libusb stubs for offline builds against the mock header.
 *
 * No device can be enumerated, opened or addressed. The version query
 * reports a synthetic 0.0.0 for offline hardware-branch link checks.
 */
#include <libusb-1.0/libusb.h>

extern "C" {
const libusb_version* libusb_get_version()
{
    static const libusb_version version{0, 0, 0, 0, "", "offline stub"};
    return &version;
}
int libusb_init(libusb_context**) { return -1; }
uint8_t libusb_get_bus_number(libusb_device*) { return 0; }
uint8_t libusb_get_device_address(libusb_device*) { return 0; }
void libusb_exit(libusb_context*) {}
ssize_t libusb_get_device_list(libusb_context*, libusb_device***) { return -1; }
void libusb_free_device_list(libusb_device**, int) {}
int libusb_get_device_descriptor(libusb_device*, libusb_device_descriptor*) { return -1; }
int libusb_open(libusb_device*, libusb_device_handle**) { return -1; }
void libusb_close(libusb_device_handle*) {}
int libusb_kernel_driver_active(libusb_device_handle*, int) { return 1; }
int libusb_claim_interface(libusb_device_handle*, int) { return -1; }
int libusb_release_interface(libusb_device_handle*, int) { return -1; }
int libusb_control_transfer(libusb_device_handle*, uint8_t, uint8_t, uint16_t, uint16_t,
                            unsigned char*, uint16_t, unsigned int) { return -1; }
int libusb_bulk_transfer(libusb_device_handle*, unsigned char, unsigned char*, int, int*,
                         unsigned int) { return -1; }
int libusb_interrupt_transfer(libusb_device_handle*, unsigned char, unsigned char*, int, int*,
                              unsigned int) { return -1; }
}
