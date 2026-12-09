// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_CALIBRATION_CONTROL_H
#define BACKEND_OPTICBOOK4800_CALIBRATION_CONTROL_H

/**
 * @file
 * @brief Checked RGB16 calibration scan starts and post-read SCAN clears.
 *
 * Uses the session's borrowed, serialized hardware capability.
 */

#include <array>
#include <cstdint>
#include "opticbook4800_scan_start_reference.h"

namespace opticbook4800 {

/**
 * @brief Fresh register reads, the bounded REG01 write and the REG0F trigger.
 *
 * Each read must be fresh and USB-validated. The owner must serialize all
 * transactions, establish the remaining stage configuration (including the
 * stage window, installed by the bounded port), and arrange safe
 * motor/positioning and recovery independently. These are not implied by
 * successful register comparisons. There is no geometry writer here.
 */
class CalibrationStartPort {
public:
    virtual ~CalibrationStartPort() = default;
    /** @return True only for a fresh, validated response; value is meaningful only on success. */
    virtual bool read_register(std::uint8_t address, std::uint8_t& value) = 0;
    /**
     * @brief Writes REG01 once to enable the captured calibration stage.
     *
     * Only 0x03 (preliminary/dark) or 0x23 (bright) is allowed by the
     * checked start controller. This is a potentially motor-active write:
     * the bounded port must enforce the current stage and journal.
     */
    virtual bool write_reg01(std::uint8_t value) = 0;
    /** @brief Issues the single guarded REG0F start command; a failed acknowledgement is not retryable. */
    virtual bool write_reg0f_one() = 0;
};

/**
 * @brief Allows at most seven ordered REG0F starts for a capture-backed profile.
 *
 * Five one-line acquisitions (third line wide for the selected speed),
 * followed by 32 dark and 48 bright rows. For each start, compares fresh
 * register values against the observed REG01/02/03/04, line count and raw
 * horizontal-window geometry (DPISET and exact pixel bounds). Requires
 * SCAN clear, then sets REG01.SCAN in a
 * single checked write, verifies the resulting state, and only then issues
 * REG0F. A failure permanently prevents another attempt.
 *
 * @warning REG0F may move the carriage. The session owner must establish
 * mechanical readiness and handle recovery independently of these checks.
 */
class CalibrationStart final {
public:
    /** Borrows a serialized start port for one ordered calibration sequence. */
    explicit CalibrationStart(
        CalibrationStartPort& port, ScanProfile area = ScanProfile::CAPTURED_CROP) noexcept
        : port_(port), area_(area) {}

    /**
     * @brief Verifies the captured LINCNT/DPISET/window bytes of the next stage.
     *
     * Read-only: the bounded port has already installed the stage window
     * (BoundedScanUsbPort::prepare_calibration_line / enter_calibration_controls).
     * Any difference fails permanently; nothing is repaired. The nine bytes
     * are read twice, as in the physically validated USB sequence.
     * @param stage Zero-based stage index, exactly the next of 0..6.
     */
    bool verify_geometry(unsigned stage);
    /**
     * @brief Checks SCAN-clear state, enables SCAN, then issues REG0F once.
     * @param stage Zero-based stage index, exactly the next of 0..6.
     */
    bool start(unsigned stage);
    /** Number of acknowledged starts in this sequence, not completed reads. */
    unsigned completed_starts() const noexcept { return completed_; }
    bool failed() const noexcept { return failed_; }

private:
    /** Expected state of REG01.SCAN during a stage check. */
    enum class ScanEnable { CLEAR, SET };
    /**
     * Reads the stage's mode and geometry registers against the selected profile, including the
     * requested SCAN bit state, then reads the mode bytes again.
     */
    bool matches_stage(unsigned stage, ScanEnable scan);
    CalibrationStartPort& port_;
    const ScanProfile area_;
    unsigned completed_ = 0;
    bool failed_ = false;
    /** Stage whose geometry was verified; kNoPreparedStage after each start. */
    static constexpr unsigned kNoPreparedStage = 7;
    unsigned prepared_stage_ = kNoPreparedStage;
};

/** @brief Minimal capability for the seven observed REG01 transitions. */
class CalibrationScanClearPort {
public:
    virtual ~CalibrationScanClearPort() = default;
    /** @return True only for a complete, validated *fresh* REG01 read. */
    virtual bool read_reg01(std::uint8_t& value) = 0;
    /** @return True only when exactly one REG01 write was acknowledged. */
    virtual bool write_reg01(std::uint8_t value) = 0;
};

/** Progress of the ordered SCAN-clear sequence. */
enum class CalibrationScanClearPhase {
    NEED_PRELIMINARY_CLEAR, NEED_DARK_CLEAR, NEED_BRIGHT_CLEAR, COMPLETE, FAILED
};

/** A separate instance handles the preliminary clears or the shading pair. */
enum class CalibrationScanClearMode { SHADING, PRELIMINARY };

/**
 * @brief Executes the observed 0x03->0x02 and 0x23->0x22 scan-bit clears.
 *
 * Each operation checks REG01 immediately before the write and reads it back
 * afterward. Failure is terminal: a timed-out write might have taken effect.
 * The preliminary mode accepts five consecutive 0x03->0x02 transitions;
 * the shading mode accepts dark then bright. Both need their own instance,
 * sharing an externally serialized register port in a full workflow.
 * The caller must ensure that its corresponding bulk acquisition completed
 * and that the full stage lifecycle is safe before invoking each method.
 *
 * @warning Clearing SCAN neither stops the motor nor performs HOME recovery.
 */
class CalibrationScanClear final {
public:
    /** Borrows a clear port for the selected ordered group of acquisitions. */
    explicit CalibrationScanClear(
        CalibrationScanClearPort& port,
        CalibrationScanClearMode mode = CalibrationScanClearMode::SHADING) noexcept
        : port_(port), mode_(mode),
          phase_(mode == CalibrationScanClearMode::SHADING
                     ? CalibrationScanClearPhase::NEED_DARK_CLEAR
                     : CalibrationScanClearPhase::NEED_PRELIMINARY_CLEAR) {}

    /** @param step Next zero-based preliminary acquisition index, 0..4. */
    bool clear_preliminary(unsigned step);
    /** @brief Clears SCAN after the complete dark read; failure is terminal. */
    bool clear_dark();
    /** @brief Clears SCAN after the complete bright read, following the dark clear. */
    bool clear_bright();
    CalibrationScanClearPhase phase() const noexcept { return phase_; }
    /** True once a clear write was attempted, not proof that SCAN is clear. */
    bool write_attempted() const noexcept { return write_attempted_; }

private:
    /**
     * Requires the current phase and exact REG01 before value; writes and verifies the after
     * value, then advances to next. Failure is terminal.
     */
    bool clear(CalibrationScanClearPhase required,
               CalibrationScanClearPhase next,
               std::uint8_t expected_before, std::uint8_t expected_after);
    CalibrationScanClearPort& port_;
    CalibrationScanClearMode mode_;
    CalibrationScanClearPhase phase_;
    unsigned preliminary_clears_ = 0;
    bool write_attempted_ = false;
};

} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_CALIBRATION_CONTROL_H
