// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/**
 * @file
 * @brief USB-free AD9826 PGA model with explicit saturation rejection.
 *
 * The OpticBook 4800 AFE is AD9826-compatible by USB evidence, but the
 * fitted model does not establish the actual silicon or Windows decisions.
 */

#include "opticbook4800_afe_gain.h"

namespace opticbook4800 {

bool estimate_afe_pga_code(std::uint8_t current_code,
                                   std::uint16_t measured,
                                   std::uint16_t target,
                                   std::uint8_t& candidate) noexcept
{
    if (current_code > kMaxPgaCode || measured == 0 || measured == kAdcFullScale ||
        target == 0 || target == kAdcFullScale)
        return false;

    // Datasheet (AD9826), as used by SANE Genesys 1.4.0 low.cpp:
    // amplification(code) = 378 / (378 - 5*code), with code in [0,63].
    // Derived (arithmetic): solve amplification(new)/amplification(old)
    // = target/measured. SANE's zero-code case is recovered for old=0.
    const double ratio = static_cast<double>(measured) / target;
    constexpr double kPgaNumerator = 378.0;
    constexpr double kPgaCodeSlope = 5.0;
    const double ideal = (kPgaNumerator - (kPgaNumerator - kPgaCodeSlope * current_code) * ratio) / kPgaCodeSlope;

    // Software policy: do not silently clamp an unreachable target. The
    // caller must distinguish inability to reach a target from an AFE setting.
    if (ideal < 0.0 || ideal > kMaxPgaCode)
        return false;

    // Match SANE's truncation convention, not rounding-to-nearest. The
    // candidate is a calculation, never a command or calibration result.
    candidate = static_cast<std::uint8_t>(ideal);
    return true;
}

} // namespace opticbook4800
