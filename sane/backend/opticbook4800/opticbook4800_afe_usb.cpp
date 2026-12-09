// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/**
 * @file
 * @brief Serializes one observed 9-bit AFE write without stage controls.
 *
 * No device opening, motor command, scan start or automatic retry.
 */

#include "opticbook4800_exception_report.h"
#include "opticbook4800_registers.h"
#include "opticbook4800_usb_protocol.h"
#include "opticbook4800_afe_usb.h"

#include <array>

namespace opticbook4800 {

bool AfeUsbWriter::write(std::uint8_t afe_address, std::uint16_t value)
{
    if (attempted_) return false;
    attempted_ = true;
    if (afe_address >= kAfeRegisterCount || value > kMaxAfeWord ||
        timeout_ms_ == 0 || timeout_ms_ > kMaxScanTimeoutMs) return false;
    // Observed (USB, 300-dpi RGB; HARDWARE.md): indirect FE write as one
    // completed 6-byte ASIC batch, not separate register transfers.
    const std::array<std::uint8_t, 6> pairs{{
        gl845::REG_0x51, afe_address, gl845::REG_0x3A, static_cast<std::uint8_t>(value >> 8),
        gl845::REG_0x3B, static_cast<std::uint8_t>(value)
    }};
    try {
        return port_.send_afe_batch(pairs.data(), pairs.size(), timeout_ms_) == 6;
    } catch (...) {
        diagnostics::note_unless_refusal("usb", OPTICBOOK4800_SITE);
        return false;
    }
}

} // namespace opticbook4800
