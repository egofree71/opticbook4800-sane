// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_SCAN_START_REFERENCE_H
#define BACKEND_OPTICBOOK4800_SCAN_START_REFERENCE_H

/**
 * @file
 * @brief Read-only geometry and main-scan snapshots for each hardware profile.
 *
 * Observed (USB, RGB/gray/B&W 300 dpi): snapshots contain the last completed
 * register values before the final REG01=0x23. They are not write sequences.
 * Native presets and representative X150/dynamic-Y requests were exercised
 * on Linux hardware; see VALIDATION.md for the qualification scope.
 * Parameter calculation lives in scan_plan.h; this module performs no I/O.
 */

#include "opticbook4800_registers.h"
#include "opticbook4800_scan_session_reference.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <stdexcept>

namespace opticbook4800 {

/** @brief A reference ASIC register byte. */
struct MainStartByte {
    std::uint8_t address;
    std::uint8_t value;
};

/** @brief Windows output mode; BINARY is raw 8-bit data, not packed bits. */
enum class MainStartMode { RGB, GRAY, BINARY };

/**
 * @brief Common last-main-scan-start bytes observed in all three 300-dpi traces.
 *
 * REG01=0x23 includes the scan-enable bit; REG02=0x30 includes MTRPWR.
 * REG6A=0xFF and REG6C=0x01 also differ from idle E1.
 */
constexpr std::array<MainStartByte, 28> kMainStart300Common{{
    {0x01, 0x23}, {0x02, 0x30}, {0x03, 0x10}, {0x05, 0x48},
    {0x06, 0x10}, {0x0b, 0x4a}, {0x16, 0x23}, {0x17, 0x0c},
    {0x18, 0x13}, {0x19, 0x2a}, {0x1d, 0x84}, {0x1e, 0x10},
    {0x21, 0x49}, {0x22, 0x80}, {0x23, 0x80},
    {0x38, 0x0d}, {0x39, 0xac},
    {0x52, 0x06}, {0x53, 0x08}, {0x54, 0x0a},
    {0x55, 0x00}, {0x56, 0x02}, {0x57, 0x04},
    {0x6a, 0xff}, {0x6b, 0x30}, {0x6c, 0x01},
    {0x6e, 0x2d}, {0x80, 0xff}
}};

/**
 * @brief The 600-dpi counterpart of kMainStart300Common.
 *
 * Observed (USB, Windows full-size 600-dpi color): register
 * state written before the main start, same addresses; differs only by the
 * 600-dpi session profile (REG18, REG22/23, LPERIOD, REG6C, REG80) and the
 * main STEPNO 0x0B.
 */
constexpr std::array<MainStartByte, 28> kMainStart600Common{{
    {0x01, 0x23}, {0x02, 0x30}, {0x03, 0x10}, {0x05, 0x48},
    {0x06, 0x10}, {0x0b, 0x4a}, {0x16, 0x23}, {0x17, 0x0c},
    {0x18, 0x01}, {0x19, 0x2a}, {0x1d, 0x84}, {0x1e, 0x10},
    {0x21, 0x0b}, {0x22, 0xff}, {0x23, 0xff},
    {0x38, 0x15}, {0x39, 0x7c},
    {0x52, 0x06}, {0x53, 0x08}, {0x54, 0x0a},
    {0x55, 0x00}, {0x56, 0x02}, {0x57, 0x04},
    {0x6a, 0xff}, {0x6b, 0x30}, {0x6c, 0x2d},
    {0x6e, 0x2d}, {0x80, 0xfa}
}};

// Observed (USB, full-platen 1200-dpi RGB). Gray/B&W at 1200 dpi use
// LINESEL=0 and STEPNO=2 (confirmed in the Windows full-platen gray trace).
constexpr std::array<MainStartByte, 28> kMainStart1200Common{{
    {0x01, 0x23}, {0x02, 0x30}, {0x03, 0x10}, {0x05, 0x48},
    {0x06, 0x10}, {0x0b, 0x4a}, {0x16, 0x23}, {0x17, 0x0c},
    {0x18, 0x01}, {0x19, 0x2a}, {0x1d, 0x84}, {0x1e, 0x11},
    {0x21, 0x01}, {0x22, 0x80}, {0x23, 0x80},
    {0x38, 0x2a}, {0x39, 0xf8},
    {0x52, 0x08}, {0x53, 0x0a}, {0x54, 0x00},
    {0x55, 0x02}, {0x56, 0x04}, {0x57, 0x06},
    {0x6a, 0xff}, {0x6b, 0x30}, {0x6c, 0x2d},
    {0x6e, 0x2d}, {0x80, 0xfa}
}};

/**
 * @brief Eight mode-dependent bytes captured at the main-image start.
 *
 * The gray and binary modes use the same raw 8-bit layout and control
 * bytes in these captures. Values depend on the recorded scan window;
 * they are NOT general settings for arbitrary 300-dpi scan dimensions.
 */
constexpr std::array<MainStartByte, 8> kMainStart300Rgb{{
    {0x04, 0x22}, {0x20, 0x35}, {0x26, 0x08}, {0x27, 0x18},
    {0x35, 0x00}, {0x36, 0x0b}, {0x37, 0x0a}, {0xf8, 0x05}
}};
constexpr std::array<MainStartByte, 8> kMainStart300Mono{{
    {0x04, 0x2a}, {0x20, 0x12}, {0x26, 0x08}, {0x27, 0x0c},
    {0x35, 0x00}, {0x36, 0x1f}, {0x37, 0xd6}, {0xf8, 0x23}
}};

/** @brief Raw main-image transfer dimensions and declared byte count. */
struct MainStartFrame {
    std::uint32_t width_pixels;
    std::uint32_t raw_lines;
    std::uint32_t bytes_per_pixel;
    std::uint64_t declared_bytes;
};

constexpr MainStartFrame kMainStart300RgbFrame{1342, 2072, 3, 8341872};
constexpr MainStartFrame kMainStart300MonoFrame{1342, 2060, 1, 2764520};

/**
 * @brief Full-platen RGB geometry captured under Windows at 300 dpi.
 *
 * Observed (USB, older full-area 300-dpi color session; docs/HARDWARE.md,
 * Custom resolutions): STRPIXEL=67, ENDPIXEL=2617, LINCNT=3523.
 * The 12 RGB channel-offset rows leave 3511 lane-aligned raw rows;
 * Windows presents 3510 rows after one further host crop.
 * See docs/HARDWARE.md for the observed feed.
 */
constexpr MainStartFrame kMainStart300RgbFullFrame{2550, 3523, 3, 26950950};
constexpr std::uint16_t kMainStart300RgbFullStartPixel = 67;   ///< Also 100 and 150 dpi.
constexpr std::uint16_t kMainStart300RgbFullEndPixel = 2617;   ///< Also 100 dpi.

/**
 * @brief Full-platen 150-dpi frame: 300-line motor profile, DPISET 600.
 *
 * Observed (USB, full-platen RGB 150 dpi): window 67..2619 at DPISET 600 = 1276 pixels,
 * LINCNT 3523, 13,486,044 bytes; the 300-dpi session, motor tables and
 * LPERIOD are unchanged and Windows then averages raw row pairs
 * (docs/IMAGE_PIPELINE.md).
 */
constexpr MainStartFrame kMainStart150RgbFullFrame{1276, 3523, 3, 13486044};
constexpr std::uint16_t kMainStart150FullEndPixel = 2619;
/**
 * @brief Full-platen 100-dpi frames: the 300-dpi main motion at DPISET 400.
 *
 * Observed (USB, full-platen and cold RGB 100 dpi): window 67..2617
 * at DPISET 400 = 850 pixels, LINCNT 3523,
 * 8,983,650 bytes; the 300-dpi session, main-scan motor tables and LPERIOD
 * are unchanged (the calibration motion and positioning feed differ;
 * docs/HARDWARE.md). Gray: LINCNT 3511 as at 300 dpi (derived).
 */
constexpr MainStartFrame kMainStart100RgbFullFrame{850, 3523, 3, 8983650};
constexpr MainStartFrame kMainStart100MonoFullFrame{850, 3511, 1, 2984350};
/**
 * @brief Full-platen 600-dpi frames (see kMainStart600RgbFull).
 *
 * RGB observed (window 114..5214 at DPISET 1200, LINCNT 7045); gray derived.
 */
constexpr MainStartFrame kMainStart600RgbFullFrame{5100, 7045, 3, 107788500};
constexpr MainStartFrame kMainStart600MonoFullFrame{5100, 7021, 1, 35807100};
constexpr std::uint16_t kMainStart600FullStartPixel = 114;
constexpr std::uint16_t kMainStart600FullEndPixel = 5214;

// Observed (USB + PNG, full-platen 1200 dpi RGB): window 208..10408,
// 14093 raw rows, of which 48 are lane offsets and five are cropped.
// Observed (USB, full-platen 1200 dpi gray): same horizontal
// window and 14045 one-channel rows, confirming the earlier derivation.
constexpr MainStartFrame kMainStart1200RgbFullFrame{10200, 14093, 3, 431245800};
constexpr MainStartFrame kMainStart1200MonoFullFrame{10200, 14045, 1, 143259000};
constexpr std::uint16_t kMainStart1200FullStartPixel = 208;
constexpr std::uint16_t kMainStart1200FullEndPixel = 10408;

// Observed (USB, full-platen 1200 dpi gray): calibration still reads RGB16
// from six 665-Kword banks, but Windows uses the requested mono divisor d=2
// in MAXWD (HARDWARE.md, SDRAM and flow control), rather than the RGB divisor d=6.
constexpr std::uint16_t kFull1200MonoNarrowMaxwd = 0x0be3;
constexpr std::uint16_t kFull1200MonoWideMaxwd = 0x28d2;
constexpr std::uint16_t kFull1200MonoShadingMaxwd = 0x2845;

/**
 * @brief Fixed hardware geometries, independent of the SANE crop.
 *
 * CAPTURED_CROP and FULL_PLATEN_300 use the 300-dpi session and motor
 * profile. FULL_PLATEN_150 is the full platen at DPISET 600 (150 dpi
 * horizontally, 300 raw lines per inch vertically): kMainStart150RgbFullFrame.
 * FULL_PLATEN_600 is the observed 600-dpi profile (its own session, motor
 * curves and line period; SessionProfile::DPI600): kMainStart600RgbFullFrame.
 * FULL_PLATEN_100 is the observed Windows 100-dpi profile: every stage
 * after the preliminary lines reads DPISET 400 (850 pixels, hardware
 * deletion) in the 300-dpi session: kMainStart100RgbFullFrame.
 * FULL_PLATEN_1200 is the Speed1 full-platen profile, observed for RGB
 * and gray (SessionProfile::DPI1200).
 */
enum class ScanProfile { CAPTURED_CROP, FULL_PLATEN_300, FULL_PLATEN_150,
                        FULL_PLATEN_600, FULL_PLATEN_100, FULL_PLATEN_1200 };

/** @brief True for every full-platen profile. */
inline bool full_platen(ScanProfile area) noexcept
{
    return area == ScanProfile::FULL_PLATEN_300 || area == ScanProfile::FULL_PLATEN_150 ||
           area == ScanProfile::FULL_PLATEN_600 || area == ScanProfile::FULL_PLATEN_100 ||
           area == ScanProfile::FULL_PLATEN_1200;
}

/** @brief Sensor/motor session profile of an area (Speed4, Speed2 or Speed1). */
inline SessionProfile session_profile(ScanProfile area) noexcept
{
    switch (area) {
        case ScanProfile::FULL_PLATEN_1200: return SessionProfile::DPI1200;
        case ScanProfile::FULL_PLATEN_600: return SessionProfile::DPI600;
        case ScanProfile::CAPTURED_CROP:
        case ScanProfile::FULL_PLATEN_300:
        case ScanProfile::FULL_PLATEN_150:
        case ScanProfile::FULL_PLATEN_100: break;
    }

    return SessionProfile::DPI300;
}

/** @brief Raw vertical resolution of the main scan (before host reduction). */
inline unsigned vertical_dpi(ScanProfile area) noexcept
{
    switch (session_profile(area)) {
        case SessionProfile::DPI1200: return 1200u;
        case SessionProfile::DPI600: return 600u;
        case SessionProfile::DPI300: break;
    }

    return 300u;
}

/**
 * @brief REG2C/2D DPISET of the dark, bright, positioning and main stages.
 *
 * Observed (USB, full-platen profiles including cold 100 dpi):
 * 400 at 100 dpi, 600 at 150 dpi, 1200 otherwise. The
 * preliminary lines always use 1200.
 */
inline std::uint16_t stage_dpiset(ScanProfile area) noexcept
{
    switch (area) {
        case ScanProfile::FULL_PLATEN_100: return 400;
        case ScanProfile::FULL_PLATEN_150: return 600;
        case ScanProfile::CAPTURED_CROP:
        case ScanProfile::FULL_PLATEN_300:
        case ScanProfile::FULL_PLATEN_600:
        case ScanProfile::FULL_PLATEN_1200: break;
    }

    return 1200;
}

/** @brief Horizontal sensor window, REG30-33, in raw 1200-dpi sensor pixels. */
struct SensorWindow {
    std::uint16_t start_pixel; ///< STRPIXEL.
    std::uint16_t end_pixel;   ///< ENDPIXEL, exclusive.
};

/**
 * @brief Full calibration window and full-page main reference.
 *
 * Observed (USB, Windows full-size captures at 100/150/300/600/1200 dpi and
 * the 1200-dpi gray capture): every stage after the preliminary lines uses
 * the same window in the full-page case; DPISET (stage_dpiset()) sets its
 * sampled width. Partial main acquisitions derive a subwindow in ScanPlan.
 * @throws std::logic_error For CAPTURED_CROP, which has no full-platen window.
 */
inline SensorWindow full_platen_window(ScanProfile area)
{
    switch (area) {
        case ScanProfile::FULL_PLATEN_100:
        case ScanProfile::FULL_PLATEN_300:
            return {kMainStart300RgbFullStartPixel, kMainStart300RgbFullEndPixel};
        case ScanProfile::FULL_PLATEN_150:
            return {kMainStart300RgbFullStartPixel, kMainStart150FullEndPixel};
        case ScanProfile::FULL_PLATEN_600:
            return {kMainStart600FullStartPixel, kMainStart600FullEndPixel};
        case ScanProfile::FULL_PLATEN_1200:
            return {kMainStart1200FullStartPixel, kMainStart1200FullEndPixel};
        case ScanProfile::CAPTURED_CROP:
            break;
    }

    throw std::logic_error("The captured crop has no full-platen window");
}

/** @brief Reference raw-window geometry lookup. */
inline const MainStartFrame& profile_rgb_frame(ScanProfile area)
{
    switch (area) {
        case ScanProfile::CAPTURED_CROP: return kMainStart300RgbFrame;
        case ScanProfile::FULL_PLATEN_300: return kMainStart300RgbFullFrame;
        case ScanProfile::FULL_PLATEN_150: return kMainStart150RgbFullFrame;
        case ScanProfile::FULL_PLATEN_600: return kMainStart600RgbFullFrame;
        case ScanProfile::FULL_PLATEN_100: return kMainStart100RgbFullFrame;
        case ScanProfile::FULL_PLATEN_1200: return kMainStart1200RgbFullFrame;
    }

    throw std::invalid_argument("Unsupported RGB scan profile");
}

/** @brief Raw width in pixels of a preliminary RGB16 line (step 0..4); zero for an invalid step. */
inline std::uint32_t preliminary_width(ScanProfile area, unsigned step) noexcept
{
    // Observed (USB, full calibration): only the third line is wide.
    constexpr unsigned kWidePreliminaryStep = 2;
    if (step >= kPreliminaryLineCount) return 0;
    if (step != kWidePreliminaryStep) return kPreliminaryNarrowPixels;

    switch (session_profile(area)) {
        case SessionProfile::DPI1200: return kPreliminaryWidePixelsSpeed1;
        case SessionProfile::DPI600: return kPreliminaryWidePixelsSpeed2;
        case SessionProfile::DPI300: break;
    }

    return kPreliminaryWidePixelsSpeed4;
}

// Observed (USB, Windows full-area RGB 300 dpi):
// REG20=64, LINCNT=0DC3, MAXWD=000BA1; other mode bytes remain RGB.
constexpr std::array<MainStartByte, 8> kMainStart300RgbFull{{
    {0x04, 0x22}, {0x20, 0x64}, {0x26, 0x0d}, {0x27, 0xc3},
    {0x35, 0x00}, {0x36, 0x0b}, {0x37, 0xa1}, {0xf8, 0x05}
}};

/**
 * @brief Full-platen gray main start, same window as kMainStart300RgbFull.
 *
 * - Observed (USB, full-area gray/B&W 300 dpi; HARDWARE.md): window 67..2617,
 *   LINCNT 3511 (color: 3523), 8,953,050 image bytes.
 * - Observed (USB, every Windows gray/B&W main start at 300 and 600 dpi):
 *   REG04=0x2A (FILTER=G; datasheet GL845 rev. 1.02, p. 27), REGF8=0x23.
 * - Derived (binary analysis; docs/HARDWARE.md): MAXWD 0x206D and BUFSEL
 *   0x22, the Windows memory arithmetic that reproduces every captured main
 *   start, for 2550 one-byte pixels; not directly observed in the reference captures.
 */
constexpr std::array<MainStartByte, 8> kMainStart300MonoFull{{
    {0x04, 0x2a}, {0x20, 0x22}, {0x26, 0x0d}, {0x27, 0xb7},
    {0x35, 0x00}, {0x36, 0x20}, {0x37, 0x6d}, {0xf8, 0x23}
}};
/** @brief Observed full-platen gray raw frame; no lane registration, but host page crop remains. */
constexpr MainStartFrame kMainStart300MonoFullFrame{2550, 3511, 1, 8953050};

/**
 * @brief Full-platen 150-dpi main starts (window and DPISET checked separately).
 *
 * RGB: observed (USB, Windows full-size 150-dpi color). Gray: REG04, REGF8
 * and LINCNT (color minus 12) as observed at 150 and 300 dpi; MAXWD and
 * BUFSEL derived (binary analysis; docs/HARDWARE.md) for 1276 bytes per
 * line, by the arithmetic that reproduces every captured main start.
 */
constexpr std::array<MainStartByte, 8> kMainStart150RgbFull{{
    {0x04, 0x22}, {0x20, 0x32}, {0x26, 0x0d}, {0x27, 0xc3},
    {0x35, 0x00}, {0x36, 0x0b}, {0x37, 0x02}, {0xf8, 0x05}
}};
constexpr std::array<MainStartByte, 8> kMainStart150MonoFull{{
    {0x04, 0x2a}, {0x20, 0x11}, {0x26, 0x0d}, {0x27, 0xb7},
    {0x35, 0x00}, {0x36, 0x1f}, {0x37, 0xce}, {0xf8, 0x23}
}};
constexpr MainStartFrame kMainStart150MonoFullFrame{1276, 3511, 1, 4480036};

/**
 * @brief Full-platen 100-dpi main starts (window and DPISET checked separately).
 *
 * RGB: observed (USB, Windows full-size 100-dpi color): MAXWD 0x0ACD, BUFSEL
 * 0x22, otherwise the 300-dpi bytes. Gray: REG04/REGF8 and LINCNT as at
 * 300 dpi; MAXWD 0x1F99 and BUFSEL 0x0C derived (binary analysis;
 * docs/HARDWARE.md) for 850 one-byte pixels, by the arithmetic that
 * reproduces every captured main start (including this RGB one).
 */
constexpr std::array<MainStartByte, 8> kMainStart100RgbFull{{
    {0x04, 0x22}, {0x20, 0x22}, {0x26, 0x0d}, {0x27, 0xc3},
    {0x35, 0x00}, {0x36, 0x0a}, {0x37, 0xcd}, {0xf8, 0x05}
}};
constexpr std::array<MainStartByte, 8> kMainStart100MonoFull{{
    {0x04, 0x2a}, {0x20, 0x0c}, {0x26, 0x0d}, {0x27, 0xb7},
    {0x35, 0x00}, {0x36, 0x1f}, {0x37, 0x99}, {0xf8, 0x23}
}};

/**
 * @brief Full-platen 600-dpi main starts and frames.
 *
 * RGB: observed (USB, Windows full-size 600-dpi color): window
 * 114..5214 at DPISET 1200 = 5100 pixels, LINCNT 7045, 107,788,500 bytes.
 * Gray: REG04/REGF8 as observed in the 600-dpi gray captures; LINCNT 7021,
 * the color count minus the 24-line B-lane offset (observed at 600 dpi in
 * the cropped pair); MAXWD 0x21AC and BUFSEL 0x39 derived (binary analysis;
 * docs/HARDWARE.md) with the 91 buffer lines of the observed 600-dpi starts.
 */
constexpr std::array<MainStartByte, 8> kMainStart600RgbFull{{
    {0x04, 0x22}, {0x20, 0xaa}, {0x26, 0x1b}, {0x27, 0x85},
    {0x35, 0x00}, {0x36, 0x0c}, {0x37, 0xe0}, {0xf8, 0x05}
}};
constexpr std::array<MainStartByte, 8> kMainStart600MonoFull{{
    {0x04, 0x2a}, {0x20, 0x39}, {0x26, 0x1b}, {0x27, 0x6d},
    {0x35, 0x00}, {0x36, 0x21}, {0x37, 0xac}, {0xf8, 0x23}
}};

// Observed (USB, 1200-dpi RGB full platen): calculated BUFSEL=501,
// transmitted low byte 245 (0xF5), not a Linux overflow policy.
// Observed (USB, full-platen 1200 dpi gray): MAXWD=0x242A,
// BUFSEL=0x5A. This confirms the derived 72 buffer lines and the 5500-period
// curve (HARDWARE.md, SDRAM and flow control): MAXWD=4*1996-1+10200/8, BUFSEL=ceil(72*10200/8192)=90.
constexpr unsigned kFull1200RgbBufferUnits = (134u * 30600u + 8191u) / 8192u;
constexpr unsigned kFull1200MonoBufferUnits = (72u * 10200u + 8191u) / 8192u;
static_assert(kFull1200RgbBufferUnits == 501 && (kFull1200RgbBufferUnits & 0xffu) == 0xf5,
              "Observed 1200-dpi RGB byte contradicts Windows buffer arithmetic");
static_assert(kFull1200MonoBufferUnits == 90, "1200-dpi mono buffer arithmetic changed");
constexpr std::array<MainStartByte, 8> kMainStart1200RgbFull{{
    {0x04, 0x22}, {0x20, 0xf5}, {0x26, 0x37}, {0x27, 0x0d},
    {0x35, 0x00}, {0x36, 0x0f}, {0x37, 0x5e}, {0xf8, 0x05}
}};
constexpr std::array<MainStartByte, 8> kMainStart1200MonoFull{{
    {0x04, 0x2a}, {0x20, static_cast<std::uint8_t>(kFull1200MonoBufferUnits)},
    {0x26, 0x36}, {0x27, 0xdd},
    {0x35, 0x00}, {0x36, 0x24}, {0x37, 0x2a}, {0xf8, 0x23}
}};

/** @brief Session-dependent main-start bytes of @p area. */
inline const std::array<MainStartByte, 28>& main_start_common(
    ScanProfile area, MainStartMode mode = MainStartMode::RGB) noexcept
{
    if (area == ScanProfile::FULL_PLATEN_1200) {
        static const auto mono = [] {
            auto bytes = kMainStart1200Common;
            for (auto& field : bytes) {
                if (field.address == gl845::REG_0x1E) field.value = 0x10;
                if (field.address == gl845::REG_STEPNO) field.value = 0x02;
            }

            return bytes;
        }();
        return mode == MainStartMode::RGB ? kMainStart1200Common : mono;
    }

    return area == ScanProfile::FULL_PLATEN_600 ? kMainStart600Common : kMainStart300Common;
}

/** @brief Selects the capture-specific reference without copying a writer. */
inline const std::array<MainStartByte, 8>& main_start_mode_bytes(
    MainStartMode mode, ScanProfile area = ScanProfile::CAPTURED_CROP)
{
    const bool rgb = mode == MainStartMode::RGB;
    if (!rgb && mode != MainStartMode::GRAY && mode != MainStartMode::BINARY)
        throw std::invalid_argument("Unsupported scan mode");
    switch (area) {
        case ScanProfile::CAPTURED_CROP: return rgb ? kMainStart300Rgb : kMainStart300Mono;
        case ScanProfile::FULL_PLATEN_300:
            return rgb ? kMainStart300RgbFull : kMainStart300MonoFull;
        case ScanProfile::FULL_PLATEN_150:
            return rgb ? kMainStart150RgbFull : kMainStart150MonoFull;
        case ScanProfile::FULL_PLATEN_600:
            return rgb ? kMainStart600RgbFull : kMainStart600MonoFull;
        case ScanProfile::FULL_PLATEN_100:
            return rgb ? kMainStart100RgbFull : kMainStart100MonoFull;
        case ScanProfile::FULL_PLATEN_1200:
            return rgb ? kMainStart1200RgbFull : kMainStart1200MonoFull;
    }

    throw std::invalid_argument("Unsupported scan profile");
}

/** @brief Returns recorded raw-frame dimensions, not SANE output parameters. */
inline const MainStartFrame& main_start_frame(
    MainStartMode mode, ScanProfile area = ScanProfile::CAPTURED_CROP)
{
    if (mode == MainStartMode::RGB) return profile_rgb_frame(area);
    if (mode != MainStartMode::GRAY && mode != MainStartMode::BINARY)
        throw std::invalid_argument("Unsupported scan mode");

    switch (area) {
        case ScanProfile::CAPTURED_CROP: return kMainStart300MonoFrame;
        case ScanProfile::FULL_PLATEN_300: return kMainStart300MonoFullFrame;
        case ScanProfile::FULL_PLATEN_150: return kMainStart150MonoFullFrame;
        case ScanProfile::FULL_PLATEN_600: return kMainStart600MonoFullFrame;
        case ScanProfile::FULL_PLATEN_100: return kMainStart100MonoFullFrame;
        case ScanProfile::FULL_PLATEN_1200: return kMainStart1200MonoFullFrame;
    }

    throw std::invalid_argument("Unsupported scan profile");
}

/**
 * @brief Offline snapshot that distinguishes missing register evidence from zero.
 *
 * Each add() represents one successfully decoded observation from a trace
 * or a synthetic test. This type has no USB write or scan-start method.
 */
class MainStartSnapshot {
public:
    /** Records a register byte and marks its address present, replacing any earlier observation. */
    void add(std::uint8_t address, std::uint8_t value) noexcept
    {
        present_[address] = true;
        values_[address] = value;
    }

    bool has(std::uint8_t address) const noexcept { return present_[address]; }
    /** Returns the stored byte; callers must check has() to distinguish an absent register. */
    std::uint8_t value(std::uint8_t address) const noexcept { return values_[address]; }

private:
    std::array<bool, 256> present_{};
    std::array<std::uint8_t, 256> values_{};
};

/** @brief Result of a reference snapshot comparison. */
struct MainStartComparison {
    std::size_t missing = 0;
    std::size_t mismatched = 0;

    bool matches() const noexcept { return missing == 0 && mismatched == 0; }
};

/**
 * @brief Window registers of every full-platen main snapshot, in read order.
 *
 * Read by ScanRegisterObserver and compared by compare_main_snapshot(), so
 * that the observed and the checked fields cannot diverge.
 */
constexpr std::array<std::uint8_t, 7> kFullPlatenMainWindowFields{{
    gl845::REG_LINCNT, gl845::REG_STRPIXEL, gl845::REG_STRPIXEL_LOW,
    gl845::REG_ENDPIXEL, gl845::REG_ENDPIXEL_LOW, gl845::REG_DPISET, gl845::REG_DPISET_LOW
}};
/** @brief Speed1 timing, ramp and GPIO registers of the main snapshot, in read order. */
constexpr std::array<std::uint8_t, 6> kSpeed1MainFields{{
    gl845::REG_0x1C, gl845::REG_FASTNO, gl845::REG_0x5A, gl845::REG_0x6D, gl845::REG_0x6F,
    gl845::REG_0x9D
}};

namespace detail {
// Software policy: compare a common register set at two distinct boundaries.
// Only REG01.SCAN differs; never treat the captured start as pre-start proof.
inline MainStartComparison compare_main_snapshot(
    const MainStartSnapshot& snapshot, bool scan_enabled, ScanProfile area,
    const std::array<MainStartByte, 28>& common,
    const std::array<MainStartByte, 8>& mode_bytes, unsigned stepno,
    bool dynamic_speed2, const SensorWindow* main_window = nullptr)
{
    MainStartComparison result;
    const auto compare = [&snapshot, &result](const MainStartByte& expected) {
        if (!snapshot.has(expected.address)) ++result.missing;

        // Datasheet (GL845 rev. 1.02, p. 53): REG6C/6D read live GPIO pin
        // levels, which need not equal the captured output latches.
        // Still require a complete register observation. Motor GPIO write
        // provenance must be established by a separate audited owner.
        else if (expected.address != gl845::REG_0x6C && expected.address != gl845::REG_0x6D &&
                 snapshot.value(expected.address) != expected.value) ++result.mismatched;
    };
    const auto ramp_groups = static_cast<std::uint8_t>(stepno);
    for (const auto& item : common) {
        if (item.address == gl845::REG_0x01 && !scan_enabled)
            compare({gl845::REG_0x01, static_cast<std::uint8_t>(item.value & ~gl845::REG_0x01_SCAN)});
        else
            compare(item);
    }

    if (dynamic_speed2)
        compare({gl845::REG_FASTNO, ramp_groups});
    for (const auto& item : mode_bytes) compare(item);

    if (full_platen(area)) {
        // The window and its horizontal DPISET must be freshly checked, not
        // only the buffer size: DPISET sets the pixel count at 100/150 dpi.
        // LINCNT[19:16] is zero for every full-platen frame.
        const auto dpiset = stage_dpiset(area);
        const auto window = main_window ? *main_window : full_platen_window(area);
        const std::array<std::uint8_t, kFullPlatenMainWindowFields.size()> expected{{
            0x00,
            gl845::high_byte(window.start_pixel), gl845::low_byte(window.start_pixel),
            gl845::high_byte(window.end_pixel), gl845::low_byte(window.end_pixel),
            gl845::high_byte(dpiset), gl845::low_byte(dpiset)
        }};
        for (std::size_t i = 0; i < expected.size(); ++i)
            compare({kFullPlatenMainWindowFields[i], expected[i]});
    }

    if (area == ScanProfile::FULL_PLATEN_1200) {
        // Observed (USB, full-platen Speed1): REG1C=0x20, REG5A=0xC0,
        // REG6D/6F GPIO latch and direction, STEPTIM 0x04, FASTNO = STEPNO.
        const std::array<std::uint8_t, kSpeed1MainFields.size()> expected{{
            0x20, ramp_groups, 0xc0, 0x00, 0x80, 0x04
        }};
        for (std::size_t i = 0; i < expected.size(); ++i)
            compare({kSpeed1MainFields[i], expected[i]});
    }

    return result;
}
} // namespace detail

/**
 * @brief Checks the prepared main-image registers before scan-enable.
 *
 * Software policy: require the selected profile's main-start bytes with
 * REG01.SCAN cleared, and require all other reference bytes unchanged.
 * The captured snapshots describe the final main start, NOT an independently
 * observed pre-start checkpoint. This is a host-side interlock, not
 * a proof of motor safety.
 * Missing register reads are failures; no USB operation is performed here.
 */
inline MainStartComparison compare_main_ready(
    const MainStartSnapshot& snapshot, MainStartMode mode,
    ScanProfile area = ScanProfile::CAPTURED_CROP)
{
    return detail::compare_main_snapshot(snapshot, false, area, main_start_common(area, mode),
                                         main_start_mode_bytes(mode, area),
                                         mode == MainStartMode::RGB ? 1u : 2u, false);
}

/**
 * @brief Checks the main-start subset for the specified profile and mode.
 *
 * Missing entries and unequal bytes are counted separately, except REG6C:
 * its pin-level read must exist but is not compared with the Windows write
 * latch. Values not in the reference are ignored. Even a successful match proves only that a
 * captured/synthetic snapshot agrees with the limited Windows evidence.
 */
inline MainStartComparison compare_main_start(
    const MainStartSnapshot& snapshot, MainStartMode mode,
    ScanProfile area = ScanProfile::CAPTURED_CROP)
{
    return detail::compare_main_snapshot(snapshot, true, area, main_start_common(area, mode),
                                         main_start_mode_bytes(mode, area),
                                         mode == MainStartMode::RGB ? 1u : 2u, false);
}

} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_SCAN_START_REFERENCE_H
