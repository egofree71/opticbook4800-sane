// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/**
 * @file
 * @brief One calibration sequence; register checks, USB framing and shading
 *        arithmetic remain in their respective components.
 */
#include "opticbook4800_exception_report.h"
#include "opticbook4800_calibration.h"

namespace opticbook4800 {

Calibration::Calibration(CalibrationActions& actions, CalibrationStartPort& start_port,
                         CalibrationUsbPort& read_port, ShadingUsbPort& shading_port,
                         CalibrationScanClearPort& clear_port, ScanProfile area,
                         unsigned main_x0, unsigned main_width) noexcept
    : area_(area), main_x0_(main_x0), main_width_(main_width),
      actions_(actions), read_port_(read_port), shading_port_(shading_port),
      start_(start_port, area),
      preliminary_clear_(clear_port, CalibrationScanClearMode::PRELIMINARY),
      shading_clear_(clear_port) {}

bool Calibration::fail() noexcept
{
    failed_at_ = phase_;
    phase_ = CalibrationPhase::FAILED;
    return false;
}

bool Calibration::start(unsigned stage)
{
    return start_.verify_geometry(stage) && start_.start(stage);
}

bool Calibration::preliminary()
{
    phase_ = CalibrationPhase::PRELIMINARY;
    for (unsigned step = 0; step < kPreliminaryLineCount; ++step) {
        preliminary_step_ = step + 1;
        const auto width = preliminary_width(area_, step);
        action_attempted_ = true;
        if (!actions_.prepare_preliminary(step, width) || !start(step)) return false;
        CalibrationUsbReadSource source(read_port_, CalibrationReadStage::PRELIMINARY_ONE_LINE,
                                        width);
        // Allocate the line before arming AHB so allocation cannot interrupt the transfer.
        std::vector<std::uint8_t> raw(source.expected_bytes());
        if (!source.arm() || !read_calibration_samples(source, raw) ||
            !preliminary_clear_.clear_preliminary(step) ||
            !actions_.finish_preliminary(step, raw))
            return false;
    }

    preliminary_step_ = 0;
    return true;
}

bool Calibration::shading(std::uint32_t width)
{
    if (!supported_shading_width(width)) return false;
    phase_ = CalibrationPhase::DARK_ACTION;
    if (!actions_.prepare_dark(width) || !start(kDarkStageIndex)) return false;

    phase_ = CalibrationPhase::DARK_READ;
    ShadingReference dark_reference;
    ShadingUpload dark_table;
    {
        CalibrationUsbReadSource dark(read_port_, CalibrationReadStage::DARK, width);
        std::vector<std::uint8_t> samples;
        if (!dark.arm() || !read_calibration_samples(dark, samples))
            return false;
        dark_reference = calculate_dark_shading(samples, width);
        dark_table = reconstruct_shading_upload(samples, dark_reference, ShadingStage::DARK);
    }

    // Observed (USB): the complete dark read precedes SCAN clear and upload.
    phase_ = CalibrationPhase::DARK_SCAN_CLEAR;
    if (!shading_clear_.clear_dark()) return false;
    phase_ = CalibrationPhase::DARK_UPLOAD;
    ShadingUsbWriter dark_writer(shading_port_);
    if (!dark_writer.upload(dark_table, width)) return false;

    // The bright action uses the already uploaded dark table (DVDSET set).
    phase_ = CalibrationPhase::BRIGHT_ACTION;
    if (!actions_.prepare_bright(width) || !start(kBrightStageIndex)) return false;
    phase_ = CalibrationPhase::BRIGHT_READ;
    ShadingUpload bright_table;
    {
        CalibrationUsbReadSource bright(read_port_, CalibrationReadStage::BRIGHT, width);
        std::vector<std::uint8_t> samples;
        if (!bright.arm() || !read_calibration_samples(bright, samples))
            return false;
        const auto reference = calculate_bright_shading(samples, dark_reference);
        bright_table = reconstruct_shading_upload(samples, reference, ShadingStage::BRIGHT);
    }

    phase_ = CalibrationPhase::BRIGHT_SCAN_CLEAR;
    if (!shading_clear_.clear_bright()) return false;
    phase_ = CalibrationPhase::BRIGHT_UPLOAD;
    ShadingUsbWriter bright_writer(shading_port_);
    if (main_width_ && main_width_ != width) {
        const auto main_table = crop_shading_upload(bright_table, width, main_x0_, main_width_);
        if (!bright_writer.upload(main_table, main_width_, true)) return false;
    } else if (!bright_writer.upload(bright_table, width)) return false;
    bright_table_ = std::move(bright_table);
    return true;
}

bool Calibration::run()
{
    if (phase_ != CalibrationPhase::NEW) return false;
    try {
        if (!preliminary() || !shading(profile_rgb_frame(area_).width_pixels) ||
            start_.completed_starts() != kCalibrationStageCount) return fail();
        phase_ = CalibrationPhase::COMPLETE;
        return true;
    } catch (...) {
        diagnostics::note_unless_refusal("scan", OPTICBOOK4800_SITE);
        return fail();
    }
}

} // namespace opticbook4800
