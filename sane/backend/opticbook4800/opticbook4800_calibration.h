// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_CALIBRATION_H
#define BACKEND_OPTICBOOK4800_CALIBRATION_H

/** @file @brief Single-use seven-stage RGB16 calibration, independent of output mode. */
#include "opticbook4800_calibration_control.h"
#include "opticbook4800_calibration_usb.h"
#include "opticbook4800_shading_usb.h"

#include <cstdint>
#include <array>
#include <utility>
#include <vector>

namespace opticbook4800 {

/** Final AFE and shading data from one *completed* calibration, not ASIC state. */
struct CalibrationResult {
    ScanProfile area = ScanProfile::CAPTURED_CROP; ///< Hardware geometry, not frontend crop.
    MainStartMode mode = MainStartMode::RGB; ///< Actual hardware mode, not host thresholding.
    std::array<std::uint16_t, 6> afe{}; ///< AFE registers 2..7, final gains/offsets.
    ShadingUpload shading; ///< Final combined dark/bright table.
};

/** Reuse is limited to the standard profiles with established direct positioning. */
inline bool supports_calibration_reuse(ScanProfile area, MainStartMode mode) noexcept
{
    return full_platen(area) && (mode == MainStartMode::RGB || mode == MainStartMode::GRAY);
}

/** Hardware transitions and AFE feedback, without issuing a calibration start. */
class CalibrationActions {
public:
    virtual ~CalibrationActions() = default;
    /**
     * @brief Establishes the controls and AFE input for the next preliminary line.
     * @param step Zero-based line index (0..4).
     * @param width Expected raw RGB pixel count for this step.
     * @return True when the stage is ready for the separate checked start.
     */
    virtual bool prepare_preliminary(unsigned step, std::uint32_t width) = 0;
    /**
     * @brief Computes and applies feedback from a completed preliminary line.
     * @pre The matching acquisition and SCAN clear have succeeded.
     * @param step Zero-based line index (0..4).
     * @param raw Complete interleaved little-endian RGB16 line, six bytes per pixel.
     * @return False on invalid data or a refused feedback operation.
     */
    virtual bool finish_preliminary(unsigned step, const std::vector<std::uint8_t>& raw) = 0;
    /**
     * @brief Prepares the 32-row dark acquisition, without triggering it.
     * @param width Raw RGB calibration width in pixels; all five preliminary lines must be complete.
     */
    virtual bool prepare_dark(std::uint32_t width) = 0;
    /**
     * @brief Prepares the 48-row bright acquisition, without triggering it.
     * @pre The dark read, SCAN clear and dark shading upload have completed.
     * @param width Raw RGB calibration width in pixels.
     */
    virtual bool prepare_bright(std::uint32_t width) = 0;
};

/** Software progress only, not evidence of the mechanical state. */
enum class CalibrationPhase {
    NEW, PRELIMINARY, DARK_ACTION, DARK_READ, DARK_SCAN_CLEAR, DARK_UPLOAD,
    BRIGHT_ACTION, BRIGHT_READ, BRIGHT_SCAN_CLEAR, BRIGHT_UPLOAD, COMPLETE, FAILED
};

/**
 * @brief Orders five one-line reads, dark shading and bright shading.
 *
 * All guarded capabilities belong to the same exclusive session. A failure
 * stops the sequence permanently. SCAN clearing is not a
 * motor STOP; after any action was attempted external recovery may be needed.
 */
class Calibration final {
public:
    /**
     * @brief Binds the ordered calibration to one exclusive device session.
     * @param actions Owner of control transitions and AFE feedback.
     * @param start_port Checked geometry and start capability.
     * @param read_port Exact raw calibration read capability.
     * @param shading_port Checked shading upload capability.
     * @param clear_port Checked post-read SCAN clear capability.
     * @param area Capture-backed hardware profile, not the presentation crop.
     * @param main_x0 Starting raw pixel in the full calibration window.
     * @param main_width Raw main-scan width; zero retains the full-width upload.
     * @pre All borrowed capabilities outlive this object and refer to the same session.
     */
    Calibration(CalibrationActions& actions, CalibrationStartPort& start_port,
                CalibrationUsbPort& read_port, ShadingUsbPort& shading_port,
                CalibrationScanClearPort& clear_port,
                ScanProfile area = ScanProfile::CAPTURED_CROP,
                unsigned main_x0 = 0, unsigned main_width = 0) noexcept;
    /**
     * @brief Runs the seven ordered RGB16 acquisitions and both shading uploads.
     * @return True only on complete calibration; false on failure or reuse.
     * Exceptions during calibration become a terminal failure, without a retry.
     */
    bool run();
    /** Moves out the complete final table, including for a partial main scan. */
    ShadingUpload take_result() {
        return phase_ == CalibrationPhase::COMPLETE ? std::move(bright_table_) : ShadingUpload{};
    }

    CalibrationPhase phase() const noexcept { return phase_; }
    /** @return Phase in which failure was latched, or NEW before a failure. */
    CalibrationPhase failed_at() const noexcept { return failed_at_; }
    /** @return Number of checked calibration starts completed, 0..7. */
    unsigned completed_starts() const noexcept { return start_.completed_starts(); }
    /** @return Current or failed preliminary line (1..5); 0 before or after the loop. */
    unsigned preliminary_step() const noexcept { return preliminary_step_; }
    /** @return True after a failed calibration in which a hardware action was attempted. */
    bool requires_external_recovery() const noexcept {
        return phase_ == CalibrationPhase::FAILED && action_attempted_;
    }

private:
    /** Records the current phase as failed_at and enters terminal FAILED; returns false. */
    bool fail() noexcept;
    /**
     * Verifies the stage geometry (read-only), then starts the zero-based calibration stage.
     */
    bool start(unsigned stage);
    /**
     * Runs the five ordered RGB16 lines, clearing SCAN and applying feedback after each; false
     * on failure.
     */
    bool preliminary();
    /**
     * Acquires and uploads dark then bright shading for width pixels; retains the dark reference
     * locally for the bright calculation.
     */
    bool shading(std::uint32_t width);

    const ScanProfile area_;
    const unsigned main_x0_, main_width_;
    CalibrationActions& actions_;
    CalibrationUsbPort& read_port_;
    ShadingUsbPort& shading_port_;
    CalibrationStart start_;
    CalibrationScanClear preliminary_clear_;
    CalibrationScanClear shading_clear_;
    bool action_attempted_ = false;
    CalibrationPhase phase_ = CalibrationPhase::NEW;
    CalibrationPhase failed_at_ = CalibrationPhase::NEW;
    unsigned preliminary_step_ = 0;
    ShadingUpload bright_table_;
};

} // namespace opticbook4800
#endif // BACKEND_OPTICBOOK4800_CALIBRATION_H
