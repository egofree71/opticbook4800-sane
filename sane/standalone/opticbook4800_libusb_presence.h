// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef OPTICBOOK4800_LIBUSB_PRESENCE_H
#define OPTICBOOK4800_LIBUSB_PRESENCE_H

/**
 * @file
 * @brief Descriptor-only USB presence polling for a SANE handle.
 */

#include "../backend/opticbook4800/opticbook4800_usb_device.h"
#include <sane/sane.h>

namespace opticbook4800 {

/** Reuses a lazily initialized context, never a device list or open device. */
class LibusbPresence {
public:
    LibusbPresence() = default;
    ~LibusbPresence() { if (context_) libusb_exit(context_); }
    LibusbPresence(const LibusbPresence&) = delete;
    LibusbPresence& operator=(const LibusbPresence&) = delete;

    /**
     * @brief Enumerates the current scanner identity without opening or claiming it.
     * @param connection Bus/address packed into an integer, or zero for absence/error.
     * @return GOOD for zero or one scanner; IO_ERROR for ambiguous or failed enumeration.
     * @pre Calls on the same instance are serialized (the handle uses its device mutex).
     */
    SANE_Status enumerate(unsigned& connection)
    {
        connection = 0;
        if (!context_ && libusb_init(&context_) != 0) {
            context_ = nullptr;
            return SANE_STATUS_IO_ERROR;
        }
        libusb_device** devices = nullptr;
        const ssize_t count = libusb_get_device_list(context_, &devices);
        if (count < 0 || !devices) {
            // Retry with a fresh context on the next query after a list failure.
            libusb_exit(context_);
            context_ = nullptr;
            return SANE_STATUS_IO_ERROR;
        }
        const auto match = match_scanner(devices, count);
        if (match.device && !match.several)
            connection = (unsigned(libusb_get_bus_number(match.device)) << 8) |
                         libusb_get_device_address(match.device);
        libusb_free_device_list(devices, 1);
        return match.several ? SANE_STATUS_IO_ERROR : SANE_STATUS_GOOD;
    }

private:
    libusb_context* context_ = nullptr;
};

} // namespace opticbook4800

#endif
