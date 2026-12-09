// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_USB_DEVICE_H
#define BACKEND_OPTICBOOK4800_USB_DEVICE_H

/**
 * @file
 * @brief Identification of the single OpticBook 4800 in a libusb device list.
 *
 * Shared by the exclusive scan transport, the read-only button source and
 * SANE device discovery. Descriptor reads only: nothing here opens a device,
 * claims an interface or issues a transfer.
 */

#include <libusb-1.0/libusb.h>

#include <cstdint>

namespace opticbook4800 {

/** USB identity of the Plustek OpticBook 4800 (GL845). */
constexpr std::uint16_t kScannerVendorId = 0x07b3;
constexpr std::uint16_t kScannerProductId = 0x1301;

/** Result of one list scan; `device` is borrowed from the list. */
struct ScannerMatch {
    libusb_device* device = nullptr; ///< Last matching device, or null.
    bool several = false;            ///< More than one matching device was listed.
    std::uint16_t device_revision = 0; ///< bcdDevice of the matching descriptor.
    std::uint16_t usb_version = 0;    ///< bcdUSB of the matching descriptor.
};

/**
 * @brief Finds the 07b3:1301 device(s) in a list from libusb_get_device_list().
 * @param devices Device list; borrowed, must stay valid while `device` is used.
 * @param count Number of entries; a negative count yields no match.
 * A device whose descriptor cannot be read is skipped. The caller decides
 * whether several matches are an error (always so before opening).
 */
inline ScannerMatch match_scanner(libusb_device* const* devices, ssize_t count)
{
    ScannerMatch match;
    for (ssize_t i = 0; i < count; ++i) {
        libusb_device_descriptor descriptor{};
        if (libusb_get_device_descriptor(devices[i], &descriptor) != 0) continue;
        if (descriptor.idVendor == kScannerVendorId &&
            descriptor.idProduct == kScannerProductId) {
            match.several = match.several || match.device != nullptr;
            match.device = devices[i];
            match.device_revision = descriptor.bcdDevice;
            match.usb_version = descriptor.bcdUSB;
        }
    }

    return match;
}

} // namespace opticbook4800

#endif
