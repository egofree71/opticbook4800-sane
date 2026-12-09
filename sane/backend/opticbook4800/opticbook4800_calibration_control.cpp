// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/**
 * @file
 * @brief Checks profile-specific calibration SCAN starts and clears.
 *
 * No USB handle or motor-control path is available here. In particular,
 * the register checks do not authorize a physical motor command.
 */

#include "opticbook4800_exception_report.h"
#include "opticbook4800_calibration_control.h"
#include "opticbook4800.h"
#include "opticbook4800_registers.h"

#include <array>
#include <stdexcept>

namespace opticbook4800 {
namespace {

struct CapturedStart {
    std::uint32_t width;
    std::uint32_t lines;
    std::uint8_t reg01;
    std::uint8_t reg02;
    std::uint8_t reg03;
    std::uint8_t reg04;
    std::uint16_t start_pixel;
    std::uint16_t end_pixel;
};

// Observed (USB, RGB 300 dpi): target register values at seven REG0F=01
// writes, used for stage checks rather than initialization.
constexpr std::array<CapturedStart, 7> kCapturedStarts{{
    {kPreliminaryNarrowPixels, 1, 0x03, 0x00, 0x10, 0x62, 0x0014, 0x0214},
    {kPreliminaryNarrowPixels, 1, 0x03, 0x00, 0x10, 0x62, 0x0014, 0x0214},
    {kPreliminaryWidePixelsSpeed4, 1, 0x03, 0x00, 0x10, 0x62, 0x0014, 0x0a39},
    {kPreliminaryNarrowPixels, 1, 0x03, 0x00, 0x10, 0x62, 0x0014, 0x0214},
    {kPreliminaryNarrowPixels, 1, 0x03, 0x00, 0x10, 0x62, 0x0014, 0x0214},
    {1342, 32, 0x03, 0x00, 0x00, 0x62, 0x0338, 0x0876},
    {1342, 48, 0x23, 0x10, 0x10, 0x62, 0x0338, 0x0876},
}};

// The registers below are a subset of the completed Windows stage snapshots.
// Software policy: the read order of each group is fixed (it is part of the
// validated USB transcript); every change of REG01/02/03/04/05, motor, lamp
// and AFE remains the responsibility of the audited stage owner and port.
using namespace gl845;

constexpr std::array<std::uint8_t, 9> kGeometryAddresses{{
    REG_LINCNT, REG_LINCNT_MID, REG_LINCNT_LOW, REG_DPISET, REG_DPISET_LOW,
    REG_STRPIXEL, REG_STRPIXEL_LOW, REG_ENDPIXEL, REG_ENDPIXEL_LOW
}};
constexpr std::array<std::uint8_t, 4> kModeAddresses{{REG_0x01, REG_0x02, REG_0x03, REG_0x04}};
constexpr std::array<std::uint8_t, 3> kLincntAddresses{{REG_LINCNT, REG_LINCNT_MID, REG_LINCNT_LOW}};

/** REG05 (DPIHW), DPISET, STRPIXEL and ENDPIXEL. */
constexpr std::array<std::uint8_t, 7> kWindowAddresses{{
    REG_0x05, REG_DPISET, REG_DPISET_LOW, REG_STRPIXEL, REG_STRPIXEL_LOW, REG_ENDPIXEL,
    REG_ENDPIXEL_LOW
}};

// Observed (USB, all calibration stages): REG05=0x40, DPIHW code 1 (1200 dpi).
constexpr std::uint8_t kCalibrationReg05 = 0x40;
constexpr unsigned kDpihw1200Code = 1;
constexpr unsigned kDpihwShift = 6;

/** Reads @p addresses in order; stops at the first failed read. */
template <std::size_t N>
bool read_registers(CalibrationStartPort& port, const std::array<std::uint8_t, N>& addresses,
                    std::array<std::uint8_t, N>& values)
{
    for (std::size_t i = 0; i < N; ++i)
        if (!port.read_register(addresses[i], values[i])) return false;
    return true;
}

CapturedStart stage_reference(unsigned stage, ScanProfile area)
{
    CapturedStart out = kCapturedStarts[stage];
    if (!full_platen(area)) return out;

    // Observed (USB, full-platen RGB at 600 and 1200 dpi): the wide third
    // preliminary line keeps its start and ends at 0x145E (Speed2) or
    // 0x28A8 (Speed1); Speed4 keeps the captured 300-dpi line.
    if (stage == 2 && area == ScanProfile::FULL_PLATEN_1200) {
        out.width = kPreliminaryWidePixelsSpeed1;
        out.end_pixel = 0x28a8;
    } else if (stage == 2 && area == ScanProfile::FULL_PLATEN_600) {
        out.width = kPreliminaryWidePixelsSpeed2;
        out.end_pixel = 0x145e;
    }

    // Dark and bright: the profile's full-platen window, same 32/48 rows
    // and start bits as the captured stages.
    if (stage >= kPreliminaryLineCount) {
        const auto window = full_platen_window(area);
        out.width = profile_rgb_frame(area).width_pixels;
        out.start_pixel = window.start_pixel;
        out.end_pixel = window.end_pixel;
    }

    return out;
}

std::array<std::uint8_t, 9> captured_geometry(unsigned stage, ScanProfile area)
{
    const auto expected = stage_reference(stage, area);
    return {{
        static_cast<std::uint8_t>((expected.lines >> 16) & kLincntHighMask),
        static_cast<std::uint8_t>(expected.lines >> 8),
        static_cast<std::uint8_t>(expected.lines),
        // Preliminary lines always use DPISET 1200; dark/bright the area's.
        static_cast<std::uint8_t>((stage >= kPreliminaryLineCount ? stage_dpiset(area) : 1200u) >> 8),
        static_cast<std::uint8_t>(stage >= kPreliminaryLineCount ? stage_dpiset(area) : 1200u),
        static_cast<std::uint8_t>(expected.start_pixel >> 8),
        static_cast<std::uint8_t>(expected.start_pixel),
        static_cast<std::uint8_t>(expected.end_pixel >> 8),
        static_cast<std::uint8_t>(expected.end_pixel)
    }};
}

} // namespace


bool CalibrationStart::verify_geometry(unsigned stage)
{
    if (failed_ || stage >= kCapturedStarts.size() ||
        stage != completed_ || prepared_stage_ != kNoPreparedStage) {
        failed_ = true;
        return false;
    }

    failed_ = true;
    try {
        const auto expected = captured_geometry(stage, area_);

        // Software policy: never repair a stage window here. The second
        // complete readback is redundant without a write, but it is part of
        // the physically validated USB sequence and is kept unchanged.
        std::array<std::uint8_t, 9> values{};
        if (!read_registers(port_, kGeometryAddresses, values) || values != expected) return false;
        if (!read_registers(port_, kGeometryAddresses, values) || values != expected) return false;
        prepared_stage_ = stage;
        failed_ = false;
        return true;
    } catch (...) {
        diagnostics::note_unless_refusal("scan", OPTICBOOK4800_SITE);
        return false;
    }
}

bool CalibrationStart::matches_stage(unsigned stage, ScanEnable scan)
{
    const auto expected = stage_reference(stage, area_);
    const std::uint8_t reg01 = scan == ScanEnable::SET ?
        expected.reg01 : static_cast<std::uint8_t>(expected.reg01 & ~REG_0x01_SCAN);
    const std::array<std::uint8_t, 4> mode_expected{{reg01, expected.reg02, expected.reg03,
                                                     expected.reg04}};
    // All four mode bytes are read before any comparison.
    std::array<std::uint8_t, 4> mode{};
    if (!read_registers(port_, kModeAddresses, mode) || mode != mode_expected) return false;


    std::array<std::uint8_t, 3> lincnt{};
    if (!read_registers(port_, kLincntAddresses, lincnt)) return false;
    const std::uint32_t lines = (std::uint32_t(lincnt[0] & kLincntHighMask) << 16) |
                                (std::uint32_t(lincnt[1]) << 8) | lincnt[2];
    if (lines != expected.lines) return false;


    std::array<std::uint8_t, 7> window_bytes{};
    if (!read_registers(port_, kWindowAddresses, window_bytes)) return false;
    const std::uint8_t reg05 = window_bytes[0];
    const HorizontalWindow window{
        // Datasheet (GL845): REG05 high bits encode DPIHW; these captured
        // stages use code 1 for 1200 DPI hardware sampling.
        (reg05 >> kDpihwShift) == kDpihw1200Code ? 1200u : 0u,
        (std::uint32_t(window_bytes[1] & kDpisetHighMask) << 8) | window_bytes[2],
        (std::uint32_t(window_bytes[3]) << 8) | window_bytes[4],
        (std::uint32_t(window_bytes[5]) << 8) | window_bytes[6]
    };

    // Observed (USB, RGB 300 dpi): DPISET=1200 and the exact horizontal
    // bounds are required, not merely an equivalent computed width.
    // Dark/bright stages at 150 and 100 dpi use DPISET 600 and 400 respectively.
    const std::uint32_t dpiset = stage >= kPreliminaryLineCount ? stage_dpiset(area_) : 1200u;
    if (reg05 != kCalibrationReg05 || window.dpiset != dpiset ||
        window.start_pixel != expected.start_pixel ||
        window.end_pixel != expected.end_pixel ||
        calculate_raw_width(window) != expected.width) return false;

    // Reads are not atomic: the start-critical bytes must not have changed
    // during this inspection. Each one is read again and compared at once.
    for (std::size_t i = 0; i < kModeAddresses.size(); ++i) {
        std::uint8_t again = 0;
        if (!port_.read_register(kModeAddresses[i], again) || again != mode[i]) return false;
    }

    return true;
}

bool CalibrationStart::start(unsigned stage)
{
    if (failed_ || stage != completed_ || stage >= kCapturedStarts.size() ||
        prepared_stage_ != stage) {
        failed_ = true;
        return false;
    }

    // Latch failure before the potentially state-changing callback. After
    // an ambiguous write, neither this instance nor the workflow retries.
    failed_ = true;
    try {
        // Observed (USB, RGB 300 dpi; HARDWARE.md): each
        // calibration start has a standalone REG01 02->03 or 22->23 write
        // before its REG0F. Software policy: verify every other captured
        // register while SCAN is still clear, then read back the enabled
        // state before issuing REG0F. This is not motor safety validation.
        if (!matches_stage(stage, ScanEnable::CLEAR)) return false;
        if (!port_.write_reg01(stage_reference(stage, area_).reg01) ||
            !matches_stage(stage, ScanEnable::SET)) return false;

        if (!port_.write_reg0f_one()) return false;

        ++completed_;
        prepared_stage_ = kNoPreparedStage;
        failed_ = false;
        return true;
    } catch (...) {
        diagnostics::note_unless_refusal("scan", OPTICBOOK4800_SITE);
        return false;
    }
}

bool CalibrationScanClear::clear(CalibrationScanClearPhase required,
                                   CalibrationScanClearPhase next,
                                   std::uint8_t expected_before,
                                   std::uint8_t expected_after)
{
    if (phase_ != required) {
        phase_ = CalibrationScanClearPhase::FAILED;
        return false;
    }

    // Latch failure *before* a potentially state-changing call. A short USB
    // completion must not cause another attempt.
    phase_ = CalibrationScanClearPhase::FAILED;
    try {
        std::uint8_t current = 0;
        if (!port_.read_reg01(current) || current != expected_before)
            return false;
        write_attempted_ = true;
        if (!port_.write_reg01(expected_after)) return false;
        if (!port_.read_reg01(current) || current != expected_after)
            return false;
        phase_ = next;
        return true;
    } catch (...) {
        diagnostics::note_unless_refusal("scan", OPTICBOOK4800_SITE);
        return false;
    }
}

bool CalibrationScanClear::clear_preliminary(unsigned step)
{
    if (mode_ != CalibrationScanClearMode::PRELIMINARY ||
        step != preliminary_clears_ || step >= kPreliminaryLineCount) {
        phase_ = CalibrationScanClearPhase::FAILED;
        return false;
    }

    // Observed (USB, RGB 300 dpi): five one-line reads each
    // end with REG01.SCAN 0x03 -> 0x02 before AFE feedback / next start.
    const auto next = step == 4 ? CalibrationScanClearPhase::COMPLETE
                                : CalibrationScanClearPhase::NEED_PRELIMINARY_CLEAR;
    if (!clear(CalibrationScanClearPhase::NEED_PRELIMINARY_CLEAR,
               next, 0x03, 0x02)) return false;
    ++preliminary_clears_;
    return true;
}

bool CalibrationScanClear::clear_dark()
{
    if (mode_ != CalibrationScanClearMode::SHADING) {
        phase_ = CalibrationScanClearPhase::FAILED;
        return false;
    }

    // Observed (USB, RGB 300 dpi; HARDWARE.md): REG01 0x03 -> 0x02.
    return clear(CalibrationScanClearPhase::NEED_DARK_CLEAR,
                 CalibrationScanClearPhase::NEED_BRIGHT_CLEAR, 0x03, 0x02);
}

bool CalibrationScanClear::clear_bright()
{
    if (mode_ != CalibrationScanClearMode::SHADING) {
        phase_ = CalibrationScanClearPhase::FAILED;
        return false;
    }

    // Observed (USB, RGB 300 dpi; HARDWARE.md): REG01 0x23 -> 0x22.
    return clear(CalibrationScanClearPhase::NEED_BRIGHT_CLEAR,
                 CalibrationScanClearPhase::COMPLETE, 0x23, 0x22);
}

} // namespace opticbook4800
