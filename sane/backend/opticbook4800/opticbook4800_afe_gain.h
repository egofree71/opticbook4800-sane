// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_AFE_GAIN_H
#define BACKEND_OPTICBOOK4800_AFE_GAIN_H

/**
 * @file
 * @brief Offline AD9826-compatible analogue gain candidate calculation.
 *
 * Used by the five-line AFE feedback policy to estimate a gain candidate.
 * It neither chooses the measurement/target nor writes to hardware.
 */

#include <cstdint>

namespace opticbook4800 {

// Datasheet (AD9826): six-bit PGA code, unsigned 16-bit ADC output.
constexpr int kMaxPgaCode = 63;
constexpr int kAdcFullScale = 65535;

/**
 * @brief Estimate an AD9826-compatible six-bit PGA code for a target level.
 *
 * Uses the PGA transfer curve also used by the pinned SANE Genesys 1.4.0
 * `compute_frontend_gain_analog_devices()` helper (low.cpp). Unlike that
 * helper's zero-gain starting point, this accepts the code used to acquire
 * `measured` and adjusts the estimate relative to that code.
 *
 * @param current_code PGA setting used when `measured` was captured, 0..63.
 * @param measured Representative 16-bit ADC level, in 1..65534.
 * @param target Requested representative level, in 1..65534.
 * @param candidate Output PGA code, changed only on success.
 * @return False for invalid/clipped input or a target outside the PGA range.
 *
 * @warning This is only the arithmetic part of the five-step feedback
 * policy. It does not infer a representative sample, target, channel mapping
 * or offset setting. Never pass its output directly to a hardware writer.
 */
bool estimate_afe_pga_code(std::uint8_t current_code,
                                   std::uint16_t measured,
                                   std::uint16_t target,
                                   std::uint8_t& candidate) noexcept;

} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_AFE_GAIN_H
