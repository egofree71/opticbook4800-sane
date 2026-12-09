// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_SCAN_SETUP_H
#define BACKEND_OPTICBOOK4800_SCAN_SETUP_H

/**
 * @file
 * @brief Bounded preparation of profile timing and initial AFE words.
 *
 * This is the borrowed-port setup of the standard session.
 * It cannot open a scanner, command movement or start an acquisition.
 */

#include "opticbook4800_afe_usb.h"
#include "opticbook4800_motor_audit.h"
#include "opticbook4800_scan_session_reference.h"

#include <cstdint>

namespace opticbook4800 {

/** Narrow, serialized hardware capabilities provided by the session port. */
class ScanSetupPort {
public:
    virtual ~ScanSetupPort() = default;
    /** @return True only for a fresh validated ASIC register byte in value. */
    virtual bool read_register(std::uint8_t address, std::uint8_t& value) = 0;
    /** @brief Collects fresh status/counter evidence; false means the output is not usable. */
    virtual bool read_motor_status(MotorAuditStatus& status) = 0;
    /** @return Exactly length acknowledged bytes, or a failure result. */
    virtual int write_timing_pairs(const std::uint8_t* pairs, unsigned length) = 0;
};

enum class ScanSetupPhase { NEW, TIMING_READY, AFE_INITIALIZED, FAILED };

/**
 * @brief Prepares the independently exercised E1-to-session timing subset.
 *
 * Checks idle HOME/counter state around each of three bounded batches. The
 * only ASIC writes are REG06, REG38/39 and REG52..57, in the order verified
 * on Linux hardware. Initial AFE values are emitted separately,
 * only if the owner has established the captured pre-AFE session state.
 * An ambiguous write latches failure; no restoration or retry is attempted.
 *
 * @warning The full Windows session contains motor-active REG02, lamp, GPIO
 * and sensor settings not handled here. Matching values does not authorize
 * moving hardware or prove AFE electrical operation.
 */
class ScanSetup final {
public:
    /**
     * @param profile Windows session whose timing values are written: the
     *        Speed4 (3500), Speed2 (5500) or Speed1 (11000), in controller
     *        period units. The port refuses values of another profile.
     */
    ScanSetup(ScanSetupPort& timing_port, AfeUsbPort& afe_port,
                 SessionProfile profile = SessionProfile::DPI300) noexcept
        : timing_port_(timing_port), afe_port_(afe_port), profile_(profile) {}
    /**
     * @brief Applies and verifies the three allowed timing batches from idle E1.
     * @return True only when timing is ready; false latches failure without retry.
     */
    bool prepare_timing();
    /**
     * @brief Writes the initial AFE words after the powered pre-AFE checks.
     * @pre Timing is ready and the owner has established the expected session state.
     * @return True only when all writes succeed.
     */
    bool initialize_afe();
    ScanSetupPhase phase() const noexcept { return phase_; }
    /** True after a potentially state-changing setup operation was attempted. */
    bool write_attempted() const noexcept { return write_attempted_; }

private:
    /**
     * Verifies timing readbacks against the profile for the specified number of completed
     * batches.
     */
    bool check_timing(unsigned completed_batches);
    /** Checks the required powered calibration state before initial AFE writes. */
    bool check_pre_afe();
    /** Reads one register and returns true only for a successful exact match. */
    bool read_equals(std::uint8_t address, std::uint8_t expected);
    ScanSetupPort& timing_port_;
    AfeUsbPort& afe_port_;
    SessionProfile profile_;
    ScanSetupPhase phase_ = ScanSetupPhase::NEW;
    bool write_attempted_ = false;
};

} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_SCAN_SETUP_H
