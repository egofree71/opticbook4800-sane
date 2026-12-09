// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Fixed V0 and E1 baseline control-IN reads and response checks.
 *
 * No USB library is linked here; the transport is supplied by the caller.
 */

#include "opticbook4800_usb_diag_core.h"

namespace opticbook4800_usb_diag {

const std::array<ProbeSpec, kProbeCount>& probe_allowlist() noexcept
{
    // Observed (USB; docs/HARDWARE.md, passive USB status diagnostic):
    // ASIC register reads return (value, 0x55); USB-core mode returns one byte.
    // Software policy: V0's four allowed vendor requests, in order.
    static const std::array<ProbeSpec, kProbeCount> requests{{
        {"REG41", 0xc0, 0x04, 0x008e, 0x4122, 2, true},
        {"REG40", 0xc0, 0x04, 0x008e, 0x4022, 2, true},
        {"REG06", 0xc0, 0x04, 0x008e, 0x0622, 2, true},
        {"USB-core 0x00", 0xc0, 0x0c, 0x008e, 0x0000, 1, false},
    }};
    return requests;
}

ProbeSpec probe_spec(std::size_t index)
{
    if (index < kProbeCount) return probe_allowlist()[index];
    const auto reg = opticbook4800::e1core::kBaselineRegisters.at(index - kProbeCount);
    return {"Baseline ASIC", 0xc0, 0x04, 0x008e,
            static_cast<std::uint16_t>((static_cast<unsigned>(reg) << 8) | 0x22), 2, true};
}

ProbeReport run_probe(ReadOnlyTransport& transport, ProbeScope scope)
{
    ProbeReport report;
    const auto first = scope == ProbeScope::BaselineSnapshot ? kProbeCount : 0;
    const auto end = scope == ProbeScope::BaselineSnapshot ? kTotalProbeCount :
                     scope == ProbeScope::FirstStatusOnly ? 1 : kProbeCount;
    for (std::size_t i = first; i < end; ++i) {
        const auto spec = probe_spec(i);
        const auto response = transport.read(i);
        if (response.transferred < 0) {
            report.error = std::string(spec.name) + ": USB transfer failed";
            return report;
        }
        if (response.transferred != spec.length) {
            report.error = std::string(spec.name) + ": unexpected response length";
            return report;
        }
        if (spec.requires_marker && response.data[1] != 0x55) {
            report.error = std::string(spec.name) + ": invalid ASIC response marker";
            return report;
        }
        report.values[i].valid = true;
        report.values[i].byte = response.data[0];
    }
    report.complete = true;
    return report;
}

} // namespace opticbook4800_usb_diag
