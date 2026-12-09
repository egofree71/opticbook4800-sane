// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_AFE_USB_H
#define BACKEND_OPTICBOOK4800_AFE_USB_H

/**
 * @file
 * @brief Restricted external AFE 9-bit write framing.
 *
 * Observed (USB, 300-dpi RGB): each completed AFE write uses three ASIC
 * register pairs: REG51=AFE address, REG3A=data bit 8, REG3B=data bits 7..0.
 */

#include "opticbook4800_usb_protocol.h"
#include <cstdint>

namespace opticbook4800 {

// Datasheet (AD9826): eight registers, 9-bit words. Registers 2..4 hold
// PGA codes, 5..7 hold offsets (sign-magnitude). Initial configuration
// also writes the two non-channel registers.
constexpr int kAfeRegisterCount = 8;
constexpr int kMaxAfeWord = 0x01ff;
constexpr int kAfeGainFirst = 2;
constexpr int kAfeOffsetFirst = 5;

/** @brief Borrowed, serialized ASIC register-batch capability. */
class AfeUsbPort {
public:
    virtual ~AfeUsbPort() = default;
    /**
     * @brief Sends the three interleaved ASIC address/value pairs for one AFE word.
     * @param pairs Six bytes in the observed AFE-write order.
     * @param length Byte count, exactly six.
     * @param timeout_ms Transfer timeout in milliseconds.
     * @return Exactly six accepted bytes; any other return is failure.
     */
    virtual int send_afe_batch(const std::uint8_t* pairs, unsigned length,
                               unsigned timeout_ms) = 0;
};

/**
 * @brief Fail-closed serializer of one externally selected 9-bit AFE word.
 *
 * Single-use; failure or ambiguous USB completion is terminal. The caller
 * must independently decide values and stage order from calibrated evidence.
 * A successful USB acknowledgement does not verify an analog AFE write.
 */
class AfeUsbWriter final {
public:
    /** Borrows the serialized AFE port for a single write; timeout is in milliseconds. */
    explicit AfeUsbWriter(AfeUsbPort& port, unsigned timeout_ms = kDefaultScanTimeoutMs) noexcept
        : port_(port), timeout_ms_(timeout_ms) {}
    /**
     * @brief Encodes and sends one external AFE word; the writer is single-use.
     * @param afe_address AFE register index (0..7).
     * @param value Nine-bit register value (0..0x1ff).
     * @return True only for a complete six-byte control-OUT.
     */
    bool write(std::uint8_t afe_address, std::uint16_t value);
    /** True once write() has been called, including an input refusal; not confirmation of USB I/O. */
    bool attempted() const noexcept { return attempted_; }
private:
    AfeUsbPort& port_;
    unsigned timeout_ms_;
    bool attempted_ = false;
};

} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_AFE_USB_H
