// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_SCAN_OBSERVER_H
#define BACKEND_OPTICBOOK4800_SCAN_OBSERVER_H

/**
 * @file
 * @brief Read-only GL845 status and profile scan-snapshot collection.
 *
 * The caller owns device access and synchronization. This module cannot
 * configure a scanner, calibrate, start an image, or move a motor.
 */

#include "opticbook4800_motor_audit.h"
#include "opticbook4800_scan_plan.h"

#include <cstdint>

namespace opticbook4800 {

/**
 * @brief Minimal register-read capability from the serialized device owner.
 *
 * Each successful result must represent one complete, validated USB register
 * response, not a timeout, short transfer, cached value or default zero.
 * The owner must serialize access; a series of reads is not atomic.
 * There is deliberately no USB writer or device opener in this interface.
 */
class ScanRegisterReader {
public:
    virtual ~ScanRegisterReader() = default;
    /** @brief Reads one ASIC register; value is usable only on a complete validated response. */
    virtual bool read_register(std::uint8_t address, std::uint8_t& value) = 0;
};

/**
 * @brief Provides read-only evidence needed by ScanHardwareStages.
 *
 * A failed/unstable status read leaves the output zeroed. A failed scan
 * snapshot is cleared, never partially published. The caller must still
 * check the mode-specific snapshot against the reference and implement
 * independently reviewed stage transitions and recovery.
 *
 * @warning A successful read is not proof of safe motion or scan readiness.
 */
class ScanRegisterObserver final {
public:
    /** Borrows a serialized reader; provide a plan for each main snapshot. */
    explicit ScanRegisterObserver(ScanRegisterReader& reader) noexcept
        : reader_(reader) {}

    /**
     * @brief Read REG01/02/40/41 and the 26/21/20-bit ASIC counters.
     *
     * The status pair is reread after the counters and must remain identical;
     * unexpected nonzero reserved counter bits cause failure. Neither a
     * consistent pair nor zero counters proves physically safe HOME.
     */
    bool read_motor_audit_status(MotorAuditStatus& out);

    /**
     * @brief Read the profile- and mode-specific ASIC bytes for a pre-start comparison.
     * @return False on any missing read or unsupported mode; output is empty.
     * @warning This does not establish that Windows actually used this
     *          pre-start state; compare_main_ready is a software policy.
     */
    bool read_main_ready_snapshot(const ScanPlan& plan, MainStartSnapshot& out);

    /**
     * @brief Read the same profile- and mode-specific bytes after the separately authorized start.
     * @return False on any missing read or unsupported mode; output is empty.
     */
    bool read_main_start_snapshot(const ScanPlan& plan, MainStartSnapshot& out);

    /**
     * @brief Diagnostics only: why the last
     * read_motor_audit_status() refused with every read answered, or null
     * (no refusal, or a failed read). For a status change, the register and
     * its first and second sample; for reserved counter bits, the register
     * and the byte read. Memory only; no request.
     */
    const char* status_refusal() const noexcept { return status_refusal_; }
    /** Address associated with the last refusal, or -1. */
    int status_refusal_register() const noexcept { return status_refusal_register_; }
    /** First status sample or reserved-bit counter byte; -1 if unavailable. */
    int status_refusal_first() const noexcept { return status_refusal_first_; }
    /** Second status sample or allowed counter mask; -1 if unavailable. */
    int status_refusal_second() const noexcept { return status_refusal_second_; }

private:
    /**
     * Collects the profile/mode-specific register set; clears output first and publishes only
     * after complete reads.
     */
    bool read_main_snapshot(const ScanPlan& plan, MainStartSnapshot& out);
    /** Reads one register into a temporary; leaves out unchanged on failure. */
    bool read_byte(std::uint8_t address, std::uint8_t& out);
    /**
     * Assembles consecutive high-byte-first registers, rejecting reserved high bits outside
     * high_mask; publishes out only on success.
     */
    bool read_counter(std::uint8_t first, unsigned byte_count, std::uint8_t high_mask,
                      std::uint32_t& out);

    ScanRegisterReader& reader_;
    const char* status_refusal_ = nullptr;
    int status_refusal_register_ = -1;
    int status_refusal_first_ = -1;
    int status_refusal_second_ = -1;
};

} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_SCAN_OBSERVER_H
