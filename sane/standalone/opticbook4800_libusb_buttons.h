// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef OPTICBOOK4800_LIBUSB_BUTTONS_H
#define OPTICBOOK4800_LIBUSB_BUTTONS_H

/**
 * @file
 * @brief Read-only libusb source of the front-panel button events.
 *
 * One call = enumerate, open the single 07b3:1301 device, claim interface 0,
 * one interrupt IN read of one byte on endpoint 0x83, release, close. The
 * interface is never held between calls, so a scan in another process can
 * claim it, and a claim refused because another handle holds it (a scan in
 * progress) is reported as BUSY without any transfer. No control or bulk
 * transfer, no retry, no clear-halt, no reset: nothing here can write a
 * register or move the carriage.
 *
 * Observed (USB, Windows): endpoint 0x83 is interrupt IN, wMaxPacketSize 1,
 * bInterval 8; Windows polls it between scans only (docs/HARDWARE.md,
 * "Physical buttons").
 */

#include "opticbook4800_sane_buttons.h"
#include "../backend/opticbook4800/opticbook4800_scan_journal.h"
#include "../backend/opticbook4800/opticbook4800_usb_device.h"

#include <libusb-1.0/libusb.h>

#include <string>

namespace opticbook4800 {

// Observed (USB, Windows and Linux panel captures): single-byte interrupt
// IN, not the bulk image endpoint. See HARDWARE.md, "Physical buttons".
constexpr std::uint8_t kPanelInterruptEndpoint = 0x83;

/** Read-only panel event source; claims and releases USB per call. */
class LibusbButtonSource final : public saneapi::ButtonEventSource {
public:
    explicit LibusbButtonSource(const char* path = kStateDirectory, bool private_fixture = false)
        : lock_path_(path), private_fixture_(private_fixture) {}
    /** Releases the lazily initialized USB context; no interface is held between reads. */
    ~LibusbButtonSource() override
    {
        if (context_) libusb_exit(context_);
    }
    LibusbButtonSource(const LibusbButtonSource&) = delete;
    LibusbButtonSource& operator=(const LibusbButtonSource&) = delete;

    /**
     * Attempts one exclusive button endpoint read with the supplied timeout in milliseconds;
     * distinguishes no event, busy and failure.
     */
    saneapi::ButtonRead read_event(unsigned timeout_ms) override
    {
        using Kind = saneapi::ButtonRead::Kind;
        // Holding the same inode for this bounded poll keeps passive
        // maintenance and admission snapshots exclusive as well as scans.
        try {
            ScannerLock lock(lock_path_.c_str(), private_fixture_);
            return read_locked(timeout_ms);
        } catch (const ScannerLockBusy& error) {
            return failure(Kind::BUSY, error.what());
        } catch (const std::exception& error) {
            return failure(Kind::ERROR, error.what());
        }
    }

private:
    saneapi::ButtonRead read_locked(unsigned timeout_ms)
    {
        using Kind = saneapi::ButtonRead::Kind;
        if (!context_ && libusb_init(&context_) != 0) {
            context_ = nullptr;
            return failure(Kind::ERROR, "libusb_init failed");
        }
        libusb_device** devices = nullptr;
        const ssize_t count = libusb_get_device_list(context_, &devices);
        if (count < 0 || !devices) return failure(Kind::ERROR, "USB enumeration failed");
        const ScannerMatch match = match_scanner(devices, count);
        libusb_device* const matched = match.device;
        const bool several = match.several;
        const unsigned connection = matched && !several ?
            (unsigned(libusb_get_bus_number(matched)) << 8) | libusb_get_device_address(matched) : 0;
        libusb_device_handle* handle = nullptr;
        const int opened = matched && !several ? libusb_open(matched, &handle) : -1;
        libusb_free_device_list(devices, 1);
        if (!matched) return failure(Kind::ERROR, "scanner 07b3:1301 not found");
        if (several) return failure(Kind::ERROR, "several OpticBook devices found");
        if (opened != 0 || !handle)
            return failure(Kind::ERROR, "cannot open the scanner (permissions?)");
        saneapi::ButtonRead read;
        if (libusb_kernel_driver_active(handle, 0) != 0) {
            read = failure(Kind::ERROR, "interface 0 has a kernel driver bound");
        } else {
            const int claimed = libusb_claim_interface(handle, 0);
            if (claimed != 0) {
                // -6 = LIBUSB_ERROR_BUSY: another handle (another process) holds
                // the interface, normally for a scan. Nothing was transferred.
                read = failure(claimed == -6 ? Kind::BUSY : Kind::ERROR,
                               "interface 0 not claimed (libusb " + std::to_string(claimed) +
                                   ")");
            } else {
                unsigned char byte = 0;
                int transferred = 0;
                const int rc = libusb_interrupt_transfer(handle, kPanelInterruptEndpoint, &byte, 1, &transferred,
                                                         timeout_ms);
                if (transferred == 1 && (rc == 0 || rc == -7)) {
                    read.kind = Kind::EVENT;     // a byte received is never dropped
                    read.code = byte;
                } else if (rc == 0 || rc == -7) {
                    read.kind = Kind::NONE;      // -7 = LIBUSB_ERROR_TIMEOUT: no event
                } else {
                    read = failure(Kind::ERROR, "interrupt read failed (libusb " +
                                                    std::to_string(rc) + ")");
                }
                libusb_release_interface(handle, 0);
            }
        }
        libusb_close(handle);
        read.connection = connection;
        return read;
    }

    /** Builds a button-read failure result with its diagnostic detail. */
    static saneapi::ButtonRead failure(saneapi::ButtonRead::Kind kind, const std::string& detail)
    {
        saneapi::ButtonRead read;
        read.kind = kind;
        read.detail = detail;
        return read;
    }

    libusb_context* context_ = nullptr;
    const std::string lock_path_;
    const bool private_fixture_;
};

} // namespace opticbook4800

#endif
