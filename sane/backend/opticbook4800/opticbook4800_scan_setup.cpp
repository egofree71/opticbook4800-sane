// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/**
 * @file
 * @brief Checked timing subset and initial AFE staging for each sensor speed.
 *
 * Uses the E1 and vendor session reference through the borrowed setup port;
 * the session owns device acquisition, motion and scan start.
 */

#include "opticbook4800_exception_report.h"
#include "opticbook4800_registers.h"
#include "opticbook4800_scan_setup.h"
#include "opticbook4800_scan_session_reference.h"
#include "opticbook4800_e1_profile.h"

#include <array>
#include <stdexcept>

namespace opticbook4800 {
namespace {

/** Observed (USB): REG01 throughout setup, SCAN clear (independent of the port's constant). */
constexpr std::uint8_t kScanClearControl = 0x22;

std::uint8_t from_e1(std::uint8_t address)
{
    return e1_register_value(address);
}

std::uint8_t from_windows(std::uint8_t address, SessionProfile profile)
{
    // Retain the one validated source; do not embed a second set of numbers.
    return windows_session_value(profile, address);
}

bool no_motion_and_zero_counters(const MotorAuditStatus& status,
                                 std::uint8_t expected_reg02)
{
    const auto observed = status.controller();
    return !status.scan_enabled() && status.reg02 == expected_reg02 &&
           !observed.activity_reported() && observed.power_reported() && status.counters_zero();
}

} // namespace

bool ScanSetup::read_equals(std::uint8_t address, std::uint8_t expected)
{
    std::uint8_t observed = 0;
    return timing_port_.read_register(address, observed) && observed == expected;
}

bool ScanSetup::check_timing(unsigned completed_batches)
{
    if (completed_batches > 3 ||
        !read_equals(gl845::REG_0x01, kScanClearControl) ||
        !read_equals(gl845::REG_0x02, from_e1(gl845::REG_0x02)) ||
        !read_equals(gl845::REG_0x03, from_e1(gl845::REG_0x03)) ||
        !read_equals(gl845::REG_0x04, from_e1(gl845::REG_0x04)) ||
        !read_equals(gl845::REG_0x05, from_e1(gl845::REG_0x05)))
        return false;

    // The registers of the completed batches hold their Windows values;
    // the following ones still hold E1 (kTimingBatchOffsets: 0, 1, 3, 9).
    const unsigned written = kTimingBatchOffsets[completed_batches];
    for (std::size_t i = 0; i < kSessionTimingAddresses.size(); ++i) {
        const auto address = kSessionTimingAddresses[i];
        const bool changed = i < written;
        if (!read_equals(address, changed ? from_windows(address, profile_) : from_e1(address)))
            return false;
    }

    MotorAuditStatus status{};
    if (!timing_port_.read_motor_status(status) ||
        !motor_audit_ready_before_motion(status)) return false;
    // A second read prevents accepting a register state that changed during
    // the status observation. The physical owner must additionally serialize
    // all access to the shared device.
    return read_equals(gl845::REG_0x01, kScanClearControl) &&
           read_equals(gl845::REG_0x02, from_e1(gl845::REG_0x02));
}

bool ScanSetup::prepare_timing()
{
    if (phase_ != ScanSetupPhase::NEW) return false;
    phase_ = ScanSetupPhase::FAILED;
    try {
        if (!check_timing(0)) return false;
        for (unsigned batch = 0; batch < 3; ++batch) {
            std::array<std::uint8_t, 12> pairs{};
            const unsigned first = kTimingBatchOffsets[batch];
            const unsigned end = kTimingBatchOffsets[batch + 1];
            unsigned length = 0;
            for (unsigned i = first; i < end; ++i) {
                pairs[length++] = kSessionTimingAddresses[i];
                pairs[length++] = from_windows(kSessionTimingAddresses[i], profile_);
            }

            write_attempted_ = true;
            if (timing_port_.write_timing_pairs(pairs.data(), length) !=
                static_cast<int>(length) || !check_timing(batch + 1))
                return false;
        }

        phase_ = ScanSetupPhase::TIMING_READY;
        return true;
    } catch (...) {
        diagnostics::note_unless_refusal("scan", OPTICBOOK4800_SITE);
        return false;
    }
}

bool ScanSetup::check_pre_afe()
{
    // Observed (USB, 300-dpi RGB; docs/HARDWARE.md): Windows's first AFE
    // writes follow the full 107-register session block. This is only a
    // necessary consistency check, not a full or safe session verification.
    constexpr std::array<std::uint8_t, 14> addresses{{
        0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x38, 0x39,
        0x52, 0x53, 0x54, 0x55, 0x56, 0x57
    }};
    for (const auto address : addresses) {
        if (!read_equals(address, from_windows(address, profile_))) return false;
    }

    MotorAuditStatus status{};
    if (!timing_port_.read_motor_status(status) ||
        !no_motion_and_zero_counters(status, from_windows(gl845::REG_0x02, profile_))) return false;
    return read_equals(gl845::REG_0x01, kScanClearControl) &&
           read_equals(gl845::REG_0x02, from_windows(gl845::REG_0x02, profile_));
}

bool ScanSetup::initialize_afe()
{
    if (phase_ != ScanSetupPhase::TIMING_READY) return false;
    phase_ = ScanSetupPhase::FAILED;
    try {
        // Other session settings, including motor-active REG02, must have
        // been configured and audited by a separate physical owner. Never
        // infer this permission merely from successful timing preparation.
        if (!check_pre_afe()) return false;
        const auto& words = initial_afe_words(profile_);
        for (std::size_t i = 0; i < words.size(); ++i) {
            AfeUsbWriter writer(afe_port_);
            write_attempted_ = true;
            if (!writer.write(static_cast<std::uint8_t>(i),
                              words[i])) return false;
        }

        phase_ = ScanSetupPhase::AFE_INITIALIZED;
        return true;
    } catch (...) {
        diagnostics::note_unless_refusal("scan", OPTICBOOK4800_SITE);
        return false;
    }
}

} // namespace opticbook4800
