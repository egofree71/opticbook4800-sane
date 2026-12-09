// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_SCAN_PLAN_H
#define BACKEND_OPTICBOOK4800_SCAN_PLAN_H

/**
 * @file
 * @brief Pure acquisition and presentation planning for the OpticBook 4800.
 *
 * No USB/SANE interface or hardware action. Uses capture-backed fixed windows
 * and session templates, and derived dynamic main-scan parameters.
 * See HARDWARE.md (Custom resolutions; SDRAM and flow control).
 */

#include "opticbook4800_registers.h"
#include "opticbook4800_scan_start_reference.h"
#include "opticbook4800_motor_tables.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <stdexcept>

namespace opticbook4800 {

/** The complete aligned image the hardware path delivers. */
struct PlatenGeometry {
    std::uint32_t width_px; ///< Full presented width in pixels.
    std::uint32_t height_px; ///< Full presented height in rows.
    std::uint32_t dpi; ///< Presentation resolution in pixels per inch.
};

/** Half-open rectangle in the full presented image, in pixels. */
struct PixelRect {
    std::uint32_t x0, y0, x1, y1;
    PixelRect(std::uint32_t left = 0, std::uint32_t top = 0,
              std::uint32_t right = 0, std::uint32_t bottom = 0)
        : x0(left), y0(top), x1(right), y1(bottom) {}
    bool valid() const { return x1 > x0 && y1 > y0; }
    std::uint32_t width() const { return x1 > x0 ? x1 - x0 : 0; }
    std::uint32_t height() const { return y1 > y0 ? y1 - y0 : 0; }
};

// Derived (binary analysis + USB; HARDWARE.md, Custom resolutions): optical pitch
// in native 1200-dpi scan lines. The R..B lookahead is two lane pitches;
// Speed1 alone needs the odd-column stagger in addition.
constexpr unsigned kNativeCcdDpi = 1200;
constexpr unsigned kCcdLanePitchRows = 24;
constexpr unsigned kCcdRgbLookaheadRows = 2u * kCcdLanePitchRows;
constexpr unsigned kCcdParityRows = 4;

// Observed (vendor INI, Reflection AREAPAGE): page length measured in
// 1/1200-inch units; software floors the presentation row count.
constexpr unsigned kPageLengthUnits = 14040;
constexpr unsigned kPageUnitsPerInch = 1200;

/**
 * @brief Number of complete physical-page rows at @p lines_per_inch.
 *
 * Vendor page extent: 10200 x 14040 units of 1/1200 inch (8.5 x 11.7 in).
 * Observed (USB and vendor output images): native 300/600 dpi use
 * LINCNT = page lines + B-lane offset + 1 (3523/7045 RGB); gray uses
 * page lines + 1. Presentation discards the extra aligned line. At 1200
 * dpi RGB there are five trailing aligned rows (14093 - 48 - 14040).
 * See IMAGE_PIPELINE.md and HARDWARE.md for the comparisons.
 * Software policy: floor the page extent to complete rows. For arbitrary
 * Y, make_scan_plan() separately rounds RGB lookahead up and preserves the
 * trailing guard lines; see its LINCNT calculation.
 * @pre lines_per_inch is in the supported range (100..1200).
 */
constexpr std::uint32_t page_lines(std::uint32_t lines_per_inch)
{
    return kPageLengthUnits * lines_per_inch / kPageUnitsPerInch;
}

/** Software policy: integer SANE resolution range covered by the fixed
 *  optical profiles and dynamic Y plan; default is the 300-dpi preset. */
constexpr std::uint32_t kMinResolution = 100;
constexpr std::uint32_t kMaxResolution = 1200;
constexpr std::uint32_t kDefaultResolution = 300;

/**
 * @brief Complete pixel intervals inside the fixed 8.5 x 11.7 inch surface.
 * @param dpi Requested isotropic presentation density, 100..1200 inclusive.
 * @return Width and height rounded down to complete pixels, in pixels/rows.
 * @throws std::invalid_argument For a resolution outside the supported range.
 */
inline PlatenGeometry full_platen_geometry(std::uint32_t dpi)
{
    if (dpi < kMinResolution || dpi > kMaxResolution)
        throw std::invalid_argument("Resolution outside 100..1200");
    return {17u*dpi/2u, page_lines(dpi), dpi};
}

/**
 * @brief Select the fixed horizontal calibration identity for a SANE request.
 * @param dpi Requested integer dpi, 100..1200 inclusive.
 * @throws std::invalid_argument For a resolution outside the supported range.
 */
inline ScanProfile calibration_profile(unsigned dpi)
{
    if (dpi < kMinResolution || dpi > kMaxResolution)
        throw std::invalid_argument("Resolution outside 100..1200");
    if (dpi == 100) return ScanProfile::FULL_PLATEN_100;
    if (dpi <= 150) return ScanProfile::FULL_PLATEN_150;
    if (dpi <= 300) return ScanProfile::FULL_PLATEN_300;
    if (dpi <= 600) return ScanProfile::FULL_PLATEN_600;
    return ScanProfile::FULL_PLATEN_1200;
}

/** @brief Pure main-acquisition plan. Calibration identity and its stage settings
 * remain fixed; only the subsequent scan trajectory and presentation vary.
 * All byte counts describe the raw acquisition, including CCD/guard rows.
 * Production consumers borrow the same validated, immutable plan from the
 * acquisition owner. This data is not permission to move the scanner.
 */
struct ScanPlan {
    ScanProfile area; ///< Fixed calibration window/profile identity.
    MainStartMode mode; ///< Raw RGB8 or mono8 stream class, not SANE packed bits.
    unsigned requested; ///< Isotropic presentation DPI (native DPI for a fixture).
    unsigned x_dpi; ///< Physical horizontal samples/inch after hardware deletion.
    unsigned y_dpi; ///< Physical vertical lines/inch of the main scan.
    unsigned output_width; ///< Presented rectangle width in pixels.
    unsigned output_lines; ///< Presented rectangle height in rows.
    unsigned source_lines; ///< Acquired source rows, excluding alignment/guard rows.
    unsigned line_period; ///< LPERIOD register value, in controller timing counts.
    unsigned line_selector; ///< LINESEL field (encoded zero or one).
    unsigned cap; ///< Plateau motor-table period in table ticks; larger is slower.
    unsigned stepno; ///< STEPNO/FASTNO group count (four motor-table entries/group).
    unsigned position_steps; ///< Positioning feed after bright calibration, in motor quarter-steps.
    unsigned direct_steps; ///< Direct feed from LockPosition, in quarter-steps; zero for the historical fixture.
    unsigned maxwd; ///< 24-bit MAXWD register value, see HARDWARE.md (SDRAM and flow control).
    unsigned bufsel_units; ///< Untruncated Windows software count of 8192-byte units; REG20 uses low byte.
    MainStartFrame frame; ///< Exact raw pixel/row/channel dimensions and USB byte budget.
    std::array<MainStartByte, 28> common; ///< Expected common main-start register bytes.
    std::array<MainStartByte, 8> mode_bytes; ///< Expected stream-specific main-start bytes.
    unsigned raw_x0, raw_y0; ///< Origin in the full raw image, before alignment.
    SensorWindow window; ///< Main horizontal sensor window (calibration remains full width).
    unsigned output_x0, output_y0; ///< Origin in the full presented image.
    /** Speed2 at a non-native vertical density: FASTNO joins the main snapshot. */
    bool dynamic_speed2() const noexcept { return area == ScanProfile::FULL_PLATEN_600 && y_dpi != 600; }
    /** True when the native 1200-dpi CCD parity offset must be corrected. */
    bool staggered() const noexcept { return x_dpi == kNativeCcdDpi; }
    /** Maximum positive lane/parity lookahead, rounded up in raw rows. */
    unsigned alignment_rows() const noexcept {
        // Derived (binary analysis + USB; HARDWARE.md, Custom resolutions): native CCD
        // lane distance 48 rows R..B; odd columns require four more at X1200.
        const unsigned offset = (frame.bytes_per_pixel == 3 ? kCcdRgbLookaheadRows : 0u) +
                                (staggered() ? kCcdParityRows : 0u);
        return (offset * y_dpi + kNativeCcdDpi - 1u) / kNativeCcdDpi;
    }
};

namespace detail {
/** Serialize the calculated main-frame fields into the existing reference layout.
 * Standard full/partial plans use these overrides; captured-crop stays literal.
 */
inline void encode_main_registers(ScanPlan& result)
{
    for (auto& b : result.common)
        if (b.address == gl845::REG_STEPNO) b.value = static_cast<std::uint8_t>(result.stepno);
    for (auto& b : result.mode_bytes)
        switch (b.address) {
        case gl845::REG_BUFSEL: b.value = static_cast<std::uint8_t>(result.bufsel_units & 255u); break;
        case gl845::REG_LINCNT_MID: b.value = static_cast<std::uint8_t>(result.frame.raw_lines >> 8); break;
        case gl845::REG_LINCNT_LOW: b.value = static_cast<std::uint8_t>(result.frame.raw_lines); break;
        case gl845::REG_MAXWD: b.value = static_cast<std::uint8_t>(result.maxwd >> 16); break;
        case gl845::REG_MAXWD_MID: b.value = static_cast<std::uint8_t>(result.maxwd >> 8); break;
        case gl845::REG_MAXWD_LOW: b.value = static_cast<std::uint8_t>(result.maxwd); break;
        default: break;  // REG04 and REGF8 keep their captured mode values.
        }
}

/** Fixed horizontal density, line period and bright-calibration ramp of a profile. */
struct ProfileTiming {
    unsigned x_dpi;          ///< Physical horizontal samples/inch after hardware deletion.
    unsigned line_period;    ///< LPERIOD of the sensor speed, in controller timing counts.
    unsigned bright_groups;  ///< Bright-stage STEPNO, in groups of four table entries.
};

// Observed (USB, native profiles and calibration stages): fixed family
// LPERIOD (Speed4 3500, Speed2 5500, Speed1 11000) and bright-start STEPNO.
inline ProfileTiming profile_timing(ScanProfile area)
{
    switch (area) {
        case ScanProfile::FULL_PLATEN_100: return {100, 3500, 23};
        case ScanProfile::FULL_PLATEN_150: return {150, 3500, 8};
        case ScanProfile::FULL_PLATEN_600: return {600, 5500, 2};
        case ScanProfile::FULL_PLATEN_1200: return {1200, 11000, 1};
        case ScanProfile::CAPTURED_CROP:
        case ScanProfile::FULL_PLATEN_300: break;
    }

    return {300, 3500, 4};
}

/** Main-image SDRAM parameters, with Windows truncation order (HARDWARE.md). */
struct MainMemoryLayout { unsigned maxwd, bufsel; };
inline MainMemoryLayout main_memory_layout(unsigned bpl, bool rgb, unsigned family,
                                          unsigned period, unsigned groups,
                                          const std::array<std::uint16_t, kMotorTableWords>& curve)
{
    constexpr unsigned kRgbBankKwords = 665, kMonoBankKwords = 1996;
    constexpr unsigned kRgbLineDivisor = 24, kMonoLineDivisor = 8;
    constexpr unsigned kSpeed2Fwdstep = 255, kOtherFwdstep = 128;
    constexpr unsigned kBufferLimitBytes = 8253440, kBufferUnitBytes = 8192;
    const unsigned maxwd = (rgb ? kRgbBankKwords : kMonoBankKwords) * 4u - 1u +
                           bpl / (rgb ? kRgbLineDivisor : kMonoLineDivisor);
    unsigned ticks = period;
    for (unsigned j = 0; j < groups * 4u; ++j) ticks += curve[j];
    ticks += (family == 600 ? kSpeed2Fwdstep : kOtherFwdstep) * curve[groups * 4u - 1u];
    const unsigned bytes = std::min(ticks / period * bpl, kBufferLimitBytes);
    return {maxwd, (bytes + kBufferUnitBytes - 1u) / kBufferUnitBytes};
}
} // namespace detail

/**
 * @brief Build a bounded plan before any hardware action.
 * @param area Fixed horizontal calibration profile matching the request.
 * @param mode Raw RGB, GRAY or historical BINARY stream (not packed output).
 * @param requested Isotropic dpi in 100..1200; zero explicitly selects the
 * native reference/legacy captured-crop fixture, never a SANE option value.
 * @return A complete plan with validated numeric bounds and presentation coverage.
 * @throws std::invalid_argument For unsupported input, incompatible profile,
 * invalid transfer/motor bounds or insufficient source coverage.
 * @warning Arithmetic constraints are not physical motor validation.
 * @see HARDWARE.md (SDRAM and flow control) and IMAGE_PIPELINE.md (custom resolutions).
 */
inline ScanPlan make_scan_plan(ScanProfile area, MainStartMode mode, unsigned requested)
{
    const auto& reference = main_start_frame(mode, area);
    const bool rgb = mode == MainStartMode::RGB;
    const unsigned family = vertical_dpi(area);
    const auto timing = detail::profile_timing(area);
    const unsigned x = timing.x_dpi;
    const unsigned period = timing.line_period;
    const unsigned bright_groups = timing.bright_groups;

    const bool crop = !full_platen(area);
    if (requested && (crop || calibration_profile(requested) != area))
        throw std::invalid_argument("Resolution/calibration profile mismatch");
    const unsigned r = requested ? requested : x;
    const unsigned y = r <= 300 ? 300 : r;

    // Observed (USB, native profiles): LINESEL 1 only for Speed1 RGB.
    // Derived (binary analysis; HARDWARE.md, Custom resolutions): dynamic plateau and group count.
    const unsigned selector = family == 1200 && rgb ? 1 : 0;
    const unsigned cap = period * (selector + 1) * y / 2400;
    const auto curve = capped_scan_curve(static_cast<std::uint16_t>(cap));
    const auto plateau_index = std::find(curve.begin(), curve.end(), cap) - curve.begin();
    const unsigned ramp_groups = static_cast<unsigned>(plateau_index) / 4 + 1;

    // Derived (arithmetic; HARDWARE.md, Custom resolutions): calibrated origin invariant and
    // full-page direct origin include ramp compensation, in motor quarter-steps.
    constexpr unsigned kRgbOrigin = 706, kMonoOrigin = 754;
    constexpr unsigned kRgbDirectOrigin = 3100, kMonoDirectOrigin = 3148;
    constexpr unsigned kCapturedCropPosition = 5430; // Observed (USB, historical 300 crop).
    const unsigned origin = rgb ? kRgbOrigin : kMonoOrigin;

    // Software policy: full-page source height floors 11.7*Y. Ceiling the
    // RGB lane lookahead covers fractional alignment; one trailing row is
    // retained normally, five in Speed1 (including parity lookahead).
    // Windows rounds the page upward and truncates the B offset; the sums
    // can differ by a row. Preserve the audited Linux convention and exact
    // legacy crop LINCNT. Derived/observed: HARDWARE.md, Custom resolutions.
    constexpr unsigned kGuardRows = 1, kSpeed1GuardRows = 5;
    const unsigned source_lines = crop ? reference.raw_lines - (rgb ? 12u : 0u) - 1u
                                     : page_lines(y);
    unsigned raw_lines = reference.raw_lines;
    if (!crop) {
        const unsigned rgb_lookahead = rgb
            ? (kCcdRgbLookaheadRows * y + kNativeCcdDpi - 1u) / kNativeCcdDpi
            : 0u;
        const unsigned trailing_rows = family == 1200 ? kSpeed1GuardRows : kGuardRows;
        raw_lines = source_lines + rgb_lookahead + trailing_rows;
    }

    const auto raw_bytes = static_cast<std::uint64_t>(reference.width_pixels) *
                           raw_lines * reference.bytes_per_pixel;
    const unsigned bpl = reference.width_pixels * reference.bytes_per_pixel;

    // Derived (binary analysis; HARDWARE.md, SDRAM and flow control): RGB/mono SDRAM bank base
    // (Kwords) and divisors, fixed FWDSTEP counts, byte limit and software
    // BUFSEL unit. Keep the order of integer truncation; the controller
    // register receives the low byte, not a saturated software count.
    if (!ramp_groups || ramp_groups * 4u > curve.size())
        throw std::invalid_argument("Scan ramp outside table");
    const auto memory = detail::main_memory_layout(bpl, rgb, family, period, ramp_groups, curve);
    const unsigned maxwd = memory.maxwd, bufsel = memory.bufsel;
    const unsigned position_steps = crop ? kCapturedCropPosition :
        origin - 4u * bright_groups - 4u * ramp_groups;
    const unsigned direct_steps = crop ? 0 :
        (rgb ? kRgbDirectOrigin : kMonoDirectOrigin) - 4u * ramp_groups;
    // Software policy: bounds covering the audited full-platen feed envelope
    // (motor quarter-steps); preserve the captured-crop fixture separately.
    constexpr unsigned kMinPosition = 300, kMaxPosition = 800;
    constexpr unsigned kMinDirect = 2700, kMaxDirect = 3200;
    if (ramp_groups == 0 || ramp_groups * 4u > curve.size() ||
        (bufsel & 255u) == 0 ||
        raw_bytes > kMainStart1200RgbFullFrame.declared_bytes || raw_lines > 0xffffu)
        throw std::invalid_argument("Scan plan outside established numeric bounds");
    if (!motor_feed_encodable(position_steps) ||
        (!crop && (position_steps < kMinPosition || position_steps > kMaxPosition ||
                  direct_steps < kMinDirect || direct_steps > kMaxDirect ||
                  !motor_feed_encodable(direct_steps))))
        throw std::invalid_argument("Scan plan outside established numeric bounds");
    // Modeled end of main/deceleration relative to the calibrated stop.
    // The standard 300 RGB has the largest envelope, rounded up to steps.
    // Derived (arithmetic; HARDWARE.md, Custom resolutions): 29215 quarter-steps, not
    // mechanical validation (see SAFETY.md and VALIDATION.md).
    constexpr unsigned kModeledTravelLimit = 29215;
    if (!crop) {
        const auto scan_steps =
            (static_cast<std::uint64_t>(raw_lines) * period * (selector + 1) + cap - 1) / cap;
        const auto modeled_end = origin + 4u * ramp_groups + scan_steps;
        if (modeled_end > kModeledTravelLimit)
            throw std::invalid_argument("Scan plan exceeds modeled full-page travel");
    }

    const auto output = full_platen_geometry(r);
    ScanPlan result{area, mode, r, x, y,
                    crop ? reference.width_pixels : output.width_px,
                    crop ? source_lines : output.height_px, source_lines,
                    period, selector, cap, ramp_groups, position_steps, direct_steps, maxwd, bufsel,
                    {reference.width_pixels, raw_lines, reference.bytes_per_pixel, raw_bytes},
                    main_start_common(area, mode), main_start_mode_bytes(mode, area),
                    0, 0, crop ? SensorWindow{0, 0} : full_platen_window(area), 0, 0};
    if (crop) return result; // Captured-crop maintenance fixture.
    if (source_lines + result.alignment_rows() > raw_lines ||
        static_cast<std::uint64_t>(result.output_width)*x > reference.width_pixels*r ||
        static_cast<std::uint64_t>(result.output_lines)*y > source_lines*r)
        throw std::invalid_argument("Uncovered presentation interval");
    detail::encode_main_registers(result);
    return result;
}

/** @brief Build the acquisition and presentation for a selected output rectangle.
 * The rectangle must be within the full presented platen. Invalid hardware
 * subwindows fall back during planning, never after moving the carriage.
 * SANE's minimum physical extent is checked separately before conversion.
 */
inline ScanPlan make_scan_plan(ScanProfile area, MainStartMode mode, unsigned requested,
                               const PixelRect& rect)
{
    if (!full_platen(area) || !requested)
        throw std::invalid_argument("Partial acquisition requires a standard profile");
    const auto full = make_scan_plan(area, mode, requested);
    // A half-inch in fixed-point mm can round one edge across a pixel
    // boundary. The backend separately checks the unrounded physical extent.
    if (!rect.valid() || rect.x1 > full.output_width || rect.y1 > full.output_lines ||
        rect.width() < (requested - 1u) / 2u || rect.height() < (requested - 1u) / 2u)
        throw std::invalid_argument("Scan rectangle outside supported geometry");
    if (rect.x0 == 0 && rect.y0 == 0 &&
        rect.x1 == full.output_width && rect.y1 == full.output_lines)
        return full;

    auto plan = full;
    plan.output_x0 = rect.x0;
    plan.output_y0 = rect.y0;
    plan.output_width = rect.width();
    plan.output_lines = rect.height();
    const auto first = [requested](unsigned edge, unsigned dpi) {
        return static_cast<unsigned>(static_cast<std::uint64_t>(edge) * dpi / requested);
    };
    const auto end = [requested](unsigned edge, unsigned dpi) {
        return static_cast<unsigned>((static_cast<std::uint64_t>(edge) * dpi + requested - 1) /
                                     requested);
    };

    // Preserve the full-width calibration and the deletion phase. Keep the
    // extra neighbor needed by the Speed1 adjacent-pixel average.
    const unsigned full_width = full.frame.width_pixels;
    unsigned left = first(rect.x0, plan.x_dpi);
    unsigned right = end(rect.x1, plan.x_dpi);
    if (plan.staggered() && requested < plan.x_dpi && right < full_width) ++right;
    if (rect.x0 == 0 && rect.x1 == full.output_width) { left = 0; right = full_width; }
    const auto curve = capped_scan_curve(static_cast<std::uint16_t>(plan.cap));
    const auto memory = [&](unsigned width) {
        return detail::main_memory_layout(width * plan.frame.bytes_per_pixel,
            mode == MainStartMode::RGB, vertical_dpi(area), plan.line_period, plan.stepno, curve);
    };
    // Derived (binary analysis; HARDWARE.md): the vendor rounds sensor
    // width up to an even pixel count. Odd widths corrupted physical 300-dpi
    // partial scans. Also avoid zero low-byte BUFSEL; satisfy both constraints
    // together, growing right where possible and left at the platen edge.
    while (((right - left) % 2u || (memory(right - left).bufsel & 255u) == 0) &&
           right - left < full_width) {
        if (right < full_width) ++right;
        else --left;
    }
    if (right > full_width || (memory(right - left).bufsel & 255u) == 0) {
        left = 0; right = full_width;
    }
    const unsigned deletion = (full.window.end_pixel - full.window.start_pixel) / full_width;
    if (!deletion || right <= left || right > full_width || (right - left) % 2u ||
        full.window.end_pixel != full.window.start_pixel + deletion * full_width)
        throw std::invalid_argument("Invalid planned horizontal window");
    plan.raw_x0 = left;
    plan.frame.width_pixels = right - left;
    plan.window = {static_cast<std::uint16_t>(full.window.start_pixel + deletion * left),
                   static_cast<std::uint16_t>(full.window.start_pixel + deletion * right)};
    const unsigned bpl = plan.frame.width_pixels * plan.frame.bytes_per_pixel;
    const auto layout = memory(plan.frame.width_pixels);
    plan.maxwd = layout.maxwd;
    plan.bufsel_units = layout.bufsel;

    // Derived (motor model, HARDWARE.md, Custom resolutions): shift the calibrated and direct
    // feeds by the same quarter-step distance, rounded down to keep the
    // endpoint (including CCD lookahead and guards) within the full-page model.
    const unsigned numerator = plan.line_period * (plan.line_selector + 1);
    const auto steps = [&](unsigned rows) {
        auto delta = static_cast<std::uint64_t>(rows) * numerator / plan.cap;
        // A zero FEEDL is forbidden. Retreat one quarter-step, not a whole
        // raw row (which can leave FEEDL zero again at 300 dpi).
        const auto position = full.position_steps + delta;
        if (delta && !motor_feed_encodable(position)) --delta;
        return delta;
    };
    const auto ceil_steps = [&](unsigned rows) {
        return (static_cast<std::uint64_t>(rows) * numerator + plan.cap - 1u) / plan.cap;
    };
    const unsigned trailing = full.frame.raw_lines - full.source_lines;
    unsigned top = first(rect.y0, plan.y_dpi);
    unsigned bottom = end(rect.y1, plan.y_dpi);
    if (rect.y0 == 0 && rect.y1 == full.output_lines) bottom = full.source_lines;
    const auto can_position = [&](unsigned start) {
        const auto delta = steps(start);
        const auto lines = bottom - start + trailing;
        return delta + ceil_steps(lines) <= ceil_steps(full.frame.raw_lines) &&
            motor_feed_encodable(full.position_steps + delta) &&
            motor_feed_encodable(full.direct_steps + delta);
    };
    // Retain the full Y path only if the adjusted feed is still unsupported.
    if (!can_position(top)) { top = 0; bottom = full.source_lines; }
    if (!can_position(top) || bottom <= top || bottom > full.source_lines)
        throw std::invalid_argument("Invalid planned vertical window");
    const auto delta = static_cast<unsigned>(steps(top));
    plan.raw_y0 = top;
    plan.source_lines = bottom - top;
    plan.frame.raw_lines = plan.source_lines + trailing;
    plan.position_steps += delta;
    plan.direct_steps += delta;
    plan.frame.declared_bytes = static_cast<std::uint64_t>(bpl) * plan.frame.raw_lines;
    if (plan.source_lines + plan.alignment_rows() > plan.frame.raw_lines ||
        plan.frame.declared_bytes > full.frame.declared_bytes ||
        plan.raw_y0 + plan.frame.raw_lines > full.frame.raw_lines)
        throw std::invalid_argument("Partial scan outside full acquisition bounds");
    detail::encode_main_registers(plan);
    return plan;
}


/** @brief Compare live pre-start readback against the selected plan, with SCAN clear.
 * No USB access or permission to move is conferred by a match.
 */
inline MainStartComparison compare_main_ready(const MainStartSnapshot& snapshot,
                                               const ScanPlan& plan)
{
    return detail::compare_main_snapshot(snapshot, false, plan.area, plan.common, plan.mode_bytes,
                                         plan.stepno, plan.dynamic_speed2(), &plan.window);
}

/** @brief Compare post-start readback against the selected plan (diagnostic). */
inline MainStartComparison compare_main_start(const MainStartSnapshot& snapshot,
                                               const ScanPlan& plan)
{
    return detail::compare_main_snapshot(snapshot, true, plan.area, plan.common, plan.mode_bytes,
                                         plan.stepno, plan.dynamic_speed2(), &plan.window);
}

} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_SCAN_PLAN_H
