// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_SHADING_USB_H
#define BACKEND_OPTICBOOK4800_SHADING_USB_H

/**
 * @file
 * @brief Bounded GL845 shading-table AHB upload, without device ownership.
 *
 * Captured USB framing is implemented here; the only I/O is via an injected
 * capability. No scanner opener, scan trigger, or motion control is provided.
 */

#include "opticbook4800_usb_protocol.h"
#include "opticbook4800_shading.h"

#include <cstddef>
#include <cstdint>

namespace opticbook4800 {

/** @brief Narrow upload capability; its owner must serialize all USB I/O. */
class ShadingUsbPort {
public:
    virtual ~ShadingUsbPort() = default;
    /** @return Eight transferred bytes, or a negative/short failure. */
    virtual int send_shading_header(const std::uint8_t* bytes, unsigned length,
                                    unsigned timeout_ms) = 0;
    /** @return Exactly length transferred bytes, or a negative/short failure. */
    virtual int send_shading_bulk(const std::uint8_t* bytes, std::size_t length,
                                  unsigned timeout_ms) = 0;
    /** @brief Read the USB-core index 0x18 upload completion byte. */
    virtual bool read_upload_status(std::uint8_t& status) = 0;
    /** @brief Waits duration milliseconds between completion polls. */
    virtual void pause_ms(unsigned duration) = 0;
};

enum class ShadingWriteState { NEW, COMPLETE, FAILED };

/**
 * @brief One-shot write of a previously reconstructed Windows shading table.
 *
 * Observed (USB, 300 dpi): AHB header 40/04/0082/0001, address 0x10014000,
 * followed by endpoint 0x02 bulk OUT. Each call accepts only the observed
 * calibration widths 1342, 1452 or 2550, the full-platen 150-dpi (1276)
 * and 600-dpi (5100) widths, the 100-dpi tables (850) and the full-platen
 * 1200-dpi (10200) tables (both Windows uploads reproduced). Logical
 * length excludes zero padding.
 * After a header or bulk attempt, any error is terminal: no retransmission.
 * The bounded 0x18 acknowledgement policy is also used in the
 * motor uploader. It is exercised by the standard lower-resolution scans.
 *
 * @warning Acknowledgement does not prove analog shading correctness;
 * the enclosing stage owner must establish the correct geometry and rest.
 */
class ShadingUsbWriter final {
public:
    /** Borrows the serialized upload port for one shading table; timeout is in milliseconds. */
    explicit ShadingUsbWriter(ShadingUsbPort& port,
                                 unsigned timeout_ms = kDefaultScanTimeoutMs) noexcept
        : port_(port), timeout_ms_(timeout_ms) {}

    /**
     * @brief Uploads one complete reconstructed shading table, once.
     * @param table Logical byte count and padded bulk payload.
     * @param width_pixels Raw upload width used to validate the table size.
     * @param partial_window True for a checked subwindow of a full calibration.
     * @return True only after exact data transfer and completion status 0x02.
     */
    bool upload(const ShadingUpload& table, std::uint32_t width_pixels,
                bool partial_window = false);
    ShadingWriteState state() const noexcept { return state_; }

private:
    ShadingUsbPort& port_;
    unsigned timeout_ms_;
    ShadingWriteState state_ = ShadingWriteState::NEW;
};

} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_SHADING_USB_H
