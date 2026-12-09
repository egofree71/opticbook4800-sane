// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/** @file @brief Exclusive libusb lifetime, transfer counts and control-IN pacing. */
#include "opticbook4800_usb_transport.h"
#include "opticbook4800_log.h"
#include "opticbook4800_build_gates.h"

#if defined(OPTICBOOK4800_SCAN300_ANY_USB)
#include "opticbook4800_usb_device.h"
#include "opticbook4800_usb_pacing.h"
#include <libusb-1.0/libusb.h>
#include <cstdio>
#include <stdexcept>
#include <thread>

namespace opticbook4800 {

namespace {
void ensure(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}
}

const char* const kClaimFailure = "Cannot claim exclusive USB interface 0";

LibusbTransactions::LibusbTransactions()
{
    ensure(libusb_init(&context_) == 0, "libusb_init failed");
    try {
        libusb_device** devices = nullptr;
        const ssize_t count = libusb_get_device_list(context_, &devices);
        ensure(count >= 0 && devices, "USB enumeration failed");
        const ScannerMatch match = match_scanner(devices, count);
        libusb_device* const matched = match.device;
        const bool several = match.several;
        int opened = -1;
        bool bound = true;
        if (matched && !several) {
            connection_id_ = (unsigned(libusb_get_bus_number(matched)) << 8) |
                             libusb_get_device_address(matched);
            opened = libusb_open(matched, &handle_);
            if (opened == 0) bound = libusb_kernel_driver_active(handle_, 0) != 0;
        }

        libusb_free_device_list(devices, 1);
        ensure(matched != nullptr, "Scanner 07b3:1301 not found");
        ensure(!several, "Multiple OpticBook devices found");
        if (opened == LIBUSB_ERROR_ACCESS) throw ScannerUsbAccessDenied();
        ensure(opened == 0 && handle_, "Cannot open scanner");
        ensure(!bound, "Interface 0 has a kernel driver bound");
        const int claimed = libusb_claim_interface(handle_, 0);
        if (claimed == LIBUSB_ERROR_ACCESS) throw ScannerUsbAccessDenied();
        if (claimed == LIBUSB_ERROR_BUSY) throw ScannerClaimFailed();
        if (claimed != 0)
            throw std::runtime_error("USB interface claim failed (libusb " + std::to_string(claimed) + ")");
        claimed_ = true;
        // Use the descriptor already read during enumeration; diagnostic only.
        // Log once per exclusive claim, not on discovery or button polls.
        char text[96];
        std::snprintf(text, sizeof text,
                      "USB device: %04x:%04x, bcdDevice=0x%04x, bcdUSB=0x%04x",
                      static_cast<unsigned>(kScannerVendorId),
                      static_cast<unsigned>(kScannerProductId),
                      static_cast<unsigned>(match.device_revision),
                      static_cast<unsigned>(match.usb_version));
        logging::log_text(logging::Level::Info, "usb", text);
    } catch (...) { close(); throw; }
}

LibusbTransactions::~LibusbTransactions()
{ close(); }

int LibusbTransactions::control_in(std::uint8_t type, std::uint8_t request, std::uint16_t value,
                   std::uint16_t index, std::uint8_t* data, unsigned length,
                   unsigned timeout_ms)
{
    const int result = libusb_control_transfer(handle_, type, request, value, index, data,
                                               static_cast<std::uint16_t>(length),
                                               timeout_ms);
    // Also after a failure: Windows waits on every path, and the next
    // request must not follow a STALL sooner than a success.
    opticbook4800_usb::wait_after_control_in(std::chrono::steady_clock::now());
    return result;
}

int LibusbTransactions::control_out(std::uint8_t type, std::uint8_t request, std::uint16_t value,
                    std::uint16_t index, const std::uint8_t* data, unsigned length,
                    unsigned timeout_ms)
{
    return libusb_control_transfer(handle_, type, request, value, index,
                                   const_cast<unsigned char*>(data),
                                   static_cast<std::uint16_t>(length), timeout_ms);
}

int LibusbTransactions::bulk_in(std::uint8_t endpoint, std::uint8_t* data, std::size_t length,
                unsigned timeout_ms)
{
    return bulk(endpoint, data, length, timeout_ms);
}

int LibusbTransactions::bulk_out(std::uint8_t endpoint, const std::uint8_t* data, std::size_t length,
                 unsigned timeout_ms)
{
    return bulk(endpoint, const_cast<unsigned char*>(data), length, timeout_ms);
}

void LibusbTransactions::pause_ms(unsigned duration_ms)
{
    std::this_thread::sleep_for(std::chrono::milliseconds(duration_ms));
}

int LibusbTransactions::bulk(std::uint8_t endpoint, unsigned char* data, std::size_t length,
             unsigned timeout_ms)
{
    // A timeout or error with a partial count is reported as a failure:
    // the caller never retries, and the port poisons itself.
    int transferred = 0;
    const int rc = libusb_bulk_transfer(handle_, endpoint, data,
                                        static_cast<int>(length), &transferred,
                                        timeout_ms);
    // A timed-out bulk transfer can have delivered a partial payload.
    // Record its count without inspecting image bytes or issuing another
    // USB request. No retry is attempted; the bounded port fails closed.
    if (rc != 0) {
        char text[160];
        std::snprintf(text, sizeof text,
                      "bulk EP 0x%02x failed: libusb=%d, transferred=%d, "
                      "requested=%zu (no retry)",
                      static_cast<unsigned>(endpoint), rc, transferred, length);
        logging::log(logging::Level::Error, "usb", text);
    }
    return rc == 0 ? transferred : rc;
}

void LibusbTransactions::close() noexcept
{
    if (claimed_) libusb_release_interface(handle_, 0);
    if (handle_) libusb_close(handle_);
    if (context_) libusb_exit(context_);
    claimed_ = false; handle_ = nullptr; context_ = nullptr;
}

} // namespace opticbook4800

#endif // OPTICBOOK4800_SCAN300_ANY_USB
