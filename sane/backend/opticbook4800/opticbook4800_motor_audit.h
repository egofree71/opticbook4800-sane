// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_MOTOR_AUDIT_H
#define BACKEND_OPTICBOOK4800_MOTOR_AUDIT_H

/**
 * @file
 * @brief Read-only motor observations and fail-closed scan-stage status guards.
 *
 * Observed (USB, 300 dpi; docs/HARDWARE.md, Motor and HOME observations):
 * the first two LockPosition moves are common to the captured sessions.
 * These predicates assess controller reports without issuing device writes.
 */

#include "opticbook4800_registers.h"
#include <cstdint>

namespace opticbook4800 {

/** @brief Independently read ASIC status and counters at one stage boundary. */
struct MotorAuditStatus {
    std::uint8_t reg01;       ///< ASIC scan-enable bit is bit 0.
    std::uint8_t reg02;       ///< Motor-power and automatic-home configuration.
    std::uint8_t reg40;       ///< Controller motion and scan-data status.
    std::uint8_t reg41;       ///< ASIC HOME, motor-enable and front-end status.
    std::uint32_t valid_words; ///< REG42..45 image words, not bytes.
    std::uint32_t feed_steps;  ///< REG48..4A, quarter-step counter.
    std::uint32_t scan_lines;  ///< REG4B..4D, raw completed-line counter.

    gl845::ControllerStatus controller() const noexcept { return {reg40, reg41}; }
    bool scan_enabled() const noexcept { return (reg01 & gl845::REG_0x01_SCAN) != 0; }
    bool motor_power_enabled() const noexcept { return (reg02 & gl845::REG_0x02_MTRPWR) != 0; }
    bool auto_home_enabled() const noexcept { return (reg02 & gl845::REG_0x02_AGOHOME) != 0; }
    bool counters_zero() const noexcept {
        return valid_words == 0 && feed_steps == 0 && scan_lines == 0;
    }
};

/**
 * @brief Checks an idle HOME-reported stage before the first motor-capable call.
 *
 * This intentionally requires REG02.MTRPWR/AGOHOME clear and no accumulated
 * image data, but permits a lamp that has been enabled for calibration.
 * All fields must come from successful USB reads; time-stale samples must
 * not be combined without a device-owner synchronization contract.
 *
 * @warning HOME is a controller report, not independent position evidence.
 */
inline bool motor_audit_ready_before_motion(const MotorAuditStatus& value) noexcept
{
    const auto status = value.controller();
    return !value.scan_enabled() && !value.motor_power_enabled() && !value.auto_home_enabled() &&
           !status.activity_reported() && status.power_reported() && status.home_reported() &&
           !status.frontend_busy() && value.counters_zero();
}

/**
 * @brief Checks inactive non-HOME staging after calibration/positioning.
 *
 * Observed (USB, 150/300/600 dpi; docs/HARDWARE.md): the calibrated
 * pre-main-scan staging state can be non-HOME with both controller motion
 * indicators clear. Motor counters are not required to reset after moving.
 * This does not establish that motor current is off or the head is safe.
 */
inline bool motor_audit_ready_before_main(const MotorAuditStatus& value) noexcept
{
    const auto status = value.controller();
    return !value.scan_enabled() && !status.activity_reported() &&
           status.power_reported() && !status.home_reported() && !status.frontend_busy() &&
           value.valid_words == 0;
}

} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_MOTOR_AUDIT_H
