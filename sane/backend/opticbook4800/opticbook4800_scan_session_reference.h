// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_SCAN_SESSION_REFERENCE_H
#define BACKEND_OPTICBOOK4800_SCAN_SESSION_REFERENCE_H

/**
 * @file
 * @brief Capture-derived session, timing and AFE references for the three speeds.
 *
 * Observed (USB): the Windows 107-pair register block precedes
 * the first eight indirect AFE writes. These logical snapshots specify
 * target values; write ordering and AFE feedback belong to the session.
 */

#include "opticbook4800_e1_profile.h"
#include "opticbook4800_registers.h"
#include <array>
#include <cstddef>
#include <cstdint>
#include <stdexcept>

namespace opticbook4800 {

/** Register values in a *logical snapshot*, not ordered USB writes. */
struct SessionRegisterPair {
    std::uint8_t address;
    std::uint8_t value;
};

// Observed (USB, 300-dpi Windows): the four registers absent from E1 are
// zero in the first session block. The textual group names are informational;
// even SENSOR/TIMING and AFE LATCH must not be replayed in isolation.
struct SessionDelta {
    std::uint8_t address;
    std::uint8_t rgb;
    std::uint8_t gray;
    const char* group;
};
constexpr std::array<SessionDelta, 27> kWindows300DpiSessionDelta{{
    {0x02, 0x78, 0x78, "MOTOR/HOME"},
    {0x03, 0x10, 0x10, "LAMP"},
    {0x04, 0x22, 0x2a, "AFE/MODE"},
    {0x06, 0x10, 0x10, "SCAN MODE"},
    {0x16, 0x23, 0x23, "SENSOR/TIMING"},
    {0x18, 0x13, 0x13, "SENSOR/TIMING"},
    {0x1a, 0x00, 0x00, "SENSOR/TIMING"},
    {0x1d, 0x84, 0x84, "SENSOR/TIMING"},
    {0x22, 0x80, 0x80, "MOTOR/STEP"},
    {0x23, 0x80, 0x80, "MOTOR/STEP"},
    {0x38, 0x0d, 0x0d, "LINE PERIOD"},
    {0x39, 0xac, 0xac, "LINE PERIOD"},
    {0x52, 0x06, 0x06, "AFE LATCH"},
    {0x53, 0x08, 0x08, "AFE LATCH"},
    {0x54, 0x0a, 0x0a, "AFE LATCH"},
    {0x55, 0x00, 0x00, "AFE LATCH"},
    {0x56, 0x02, 0x02, "AFE LATCH"},
    {0x57, 0x04, 0x04, "AFE LATCH"},
    {0x58, 0x19, 0x19, "AFE TIMING"},
    {0x59, 0x49, 0x49, "AFE TIMING"},
    {0x6c, 0x01, 0x01, "GPIO PINS"},
    {0x70, 0x03, 0x03, "SENSOR/TIMING"},
    {0x71, 0x04, 0x04, "SENSOR/TIMING"},
    {0x72, 0x04, 0x04, "SENSOR/TIMING"},
    {0x73, 0x05, 0x05, "SENSOR/TIMING"},
    {0x76, 0x3f, 0x3f, "SENSOR/TIMING"},
    {0x79, 0x00, 0x00, "SENSOR/TIMING"},
}};
constexpr std::array<std::uint8_t, 4> kAdditionalSessionRegisters{{
    0x61, 0x62, 0x64, 0x65
}};

// Observed (USB, 300-dpi RGB/gray/B&W): first eight external AFE writes.
// Later feedback writes depend on data and are NOT represented by this array.
constexpr std::array<std::uint16_t, 8> kWindowsAfeInitialWords{{
    0x070, 0x080, 0x000, 0x000, 0x000, 0x000, 0x000, 0x000
}};

/**
 * @brief Reconstructs the captured RGB *logical values* from the E1 source.
 *
 * Preserves E1 source order followed by four additional addresses; this
 * ordering is NOT asserted to be the vendor's 107-pair USB packet ordering.
 * Rejects duplicates, changed E1 invariants or a missing delta address.
 * The output has no device writer and must not be passed to a generic one:
 * REG02=0x78 includes motor-power/automatic-HOME controls, and other deltas
 * affect the lamp, sensor, ADC and GPIO.
 */
template<typename E1Pair, std::size_t N>
std::array<SessionRegisterPair, 107> make_windows300_rgb_session_reference(
    const std::array<E1Pair, N>& e1)
{
    if (N != 103) throw std::invalid_argument("Unexpected E1 profile size");
    std::array<SessionRegisterPair, 107> result{};
    std::array<bool, 256> seen{};
    std::size_t count = 0;
    for (const auto& pair : e1) {
        if (seen[pair.address] || pair.address == gl845::REG_0x0E || pair.address == gl845::REG_0x0F)
            throw std::invalid_argument("Duplicate or forbidden E1 register");
        seen[pair.address] = true;
        result[count++] = {pair.address, pair.value};
    }

    const auto e1_expected = [&](std::uint8_t address, std::uint8_t value) {
        for (const auto& pair : e1)
            if (pair.address == address) return pair.value == value;
        return false;
    };
    if (!e1_expected(gl845::REG_0x01, 0x22) || !e1_expected(gl845::REG_0x02, 0x48) ||
        !e1_expected(gl845::REG_0x03, 0x00) || !e1_expected(gl845::REG_0x06, 0xf0))
        throw std::invalid_argument("E1 starting state differs");
    std::array<bool, 256> delta_seen{};
    for (const auto& delta : kWindows300DpiSessionDelta) {
        if (delta_seen[delta.address] || !seen[delta.address] ||
            delta.address == gl845::REG_0x01 || delta.address == gl845::REG_0x0E ||
            delta.address == gl845::REG_0x0F)
            throw std::logic_error("Invalid Windows session delta");
        delta_seen[delta.address] = true;
        for (std::size_t i = 0; i < count; ++i)
            if (result[i].address == delta.address) {
                result[i].value = delta.rgb;
                break;
            }
    }

    for (const auto address : kAdditionalSessionRegisters) {
        if (seen[address] || address == gl845::REG_0x0E || address == gl845::REG_0x0F)
            throw std::logic_error("Duplicate extra session register");
        seen[address] = true;
        result[count++] = {address, 0x00};
    }

    if (count != result.size() || !delta_seen[0x02] ||
        !delta_seen[0x03] || !delta_seen[0x06])
        throw std::logic_error("Incomplete Windows session reference");
    return result;
}

/** @brief Sensor/motor session profile: Speed4 (300), Speed2 (600), Speed1 (1200). */
enum class SessionProfile { DPI300, DPI600, DPI1200 };

// Observed (USB; docs/HARDWARE.md): ordered session timing subset, also
// read back in the isolated Linux timing test. REG22/23 (FWDSTEP/BWDSTEP)
// belong to the powered stage, not to the pre-interlock sensor writes.
// The separate sensor subset excludes scan/motor/lamp/AFE/GPIO and action
// registers; the timing subset is owned by ScanSetup.
constexpr std::array<std::uint8_t, 9> kSessionTimingAddresses{{
    0x06, 0x38, 0x39, 0x52, 0x53, 0x54, 0x55, 0x56, 0x57
}};
constexpr std::array<std::uint8_t, 14> kSessionSensorAddresses{{
    0x16, 0x18, 0x1a, 0x1d, 0x58, 0x59,
    0x70, 0x71, 0x72, 0x73, 0x76, 0x79, 0x1c, 0x5a
}};

/** @brief Number of ordered sensor addresses used by the speed profile. */
inline std::size_t session_sensor_address_count(SessionProfile profile) noexcept
{
    return profile == SessionProfile::DPI1200 ? kSessionSensorAddresses.size() :
                                               kSessionSensorAddresses.size() - 2;
}

// Observed (USB, full calibration): five feedback lines, followed by
// dark (stage 5) and bright (stage 6); stage indices are zero-based.
constexpr unsigned kPreliminaryLineCount = 5;
constexpr unsigned kDarkStageIndex = kPreliminaryLineCount;
constexpr unsigned kBrightStageIndex = kDarkStageIndex + 1;
constexpr unsigned kCalibrationStageCount = kBrightStageIndex + 1;
// Observed (USB, all three sensor speeds): calibration is RGB16 even
// for a gray request. The third of five preliminary lines is wide.
constexpr std::uint32_t kPreliminaryNarrowPixels = 512;
constexpr std::uint32_t kPreliminaryWidePixelsSpeed4 = 2597;
constexpr std::uint32_t kPreliminaryWidePixelsSpeed2 = 5194;
constexpr std::uint32_t kPreliminaryWidePixelsSpeed1 = 10388;
/** RGB16 calibration transport: three channels of two bytes per raw pixel. */
constexpr std::uint32_t kCalibrationBytesPerPixel = 6;

// Observed (USB, full-platen 1200 dpi RGB): Speed1 initial AFE words.
// Later gain/offset words are measured by the existing feedback algorithm.
constexpr std::array<std::uint16_t, 8> kWindowsAfeInitialWords1200{{
    0x0f8, 0x080, 0x01f, 0x01f, 0x01f, 0x000, 0x000, 0x000
}};

/** Initial eight AFE words for the selected speed, before measured feedback. */
inline const std::array<std::uint16_t, 8>& initial_afe_words(SessionProfile profile)
{
    return profile == SessionProfile::DPI1200 ? kWindowsAfeInitialWords1200 :
                                               kWindowsAfeInitialWords;
}

// Observed (USB, RGB 300 dpi; HARDWARE.md): eight initial writes, 41
// completed writes before the main image. Software policy: bound all
// fresh sessions to that total, including measured feedback.
constexpr unsigned kInitialAfeWordCount = 8;
static_assert(kWindowsAfeInitialWords.size() == kInitialAfeWordCount &&
              kWindowsAfeInitialWords1200.size() == kInitialAfeWordCount,
              "Captured initial AFE sequence must have eight words");
constexpr unsigned kMaxSessionAfeWrites = 41;
// Observed (USB, successive full-platen pages): eight initial words
// followed by six restored offset/gain words, in that order.
constexpr unsigned kCachedAfeWordCount = kInitialAfeWordCount + 6;

// Observed timing subset: three transfers of 1, 2 and 6 register pairs.
// Offsets are into kSessionTimingAddresses; the last is exclusive.
constexpr std::array<unsigned, 4> kTimingBatchOffsets{{0, 1, 3, 9}};

/**
 * @brief The session values of the 600-dpi profile that differ from 300 dpi.
 *
 * Observed (USB, full and cropped 600 dpi): only these session registers
 * differ from 300 dpi; vendor configuration `Speed2` and
 * `Reflection\Color\600` give the same values. Datasheet (GL845 rev. 1.02):
 * REG18 CKSEL (p. 33), REG22/23 FWDSTEP/BWDSTEP, REG38/39 LPERIOD 5500,
 * REG80 motor-driver Vref per move type (VRSCAN/VRBACK 2 instead of 3,
 * p. 60), REG6C/REGA6/REGA8 GPIO outputs (REG6C keeps its E1 value).
 */
constexpr std::array<SessionRegisterPair, 16> kWindows600DpiSessionChanges{{
    {0x18, 0x01}, {0x1a, 0x30}, {0x22, 0xff}, {0x23, 0xff},
    {0x38, 0x15}, {0x39, 0x7c}, {0x58, 0x01}, {0x59, 0x31},
    {0x6c, 0x2d}, {0x70, 0x00}, {0x71, 0x01}, {0x72, 0x01},
    {0x73, 0x02}, {0x80, 0xfa}, {0xa6, 0x8c}, {0xa8, 0x09}
}};

// Observed (USB, full-platen 1200-dpi RGB): Speed1 changes
// relative to Speed4. REG6D is a GPIO port (GL845 rev. 1.02, p. 53),
// not a timing register; its latch write belongs to the powered boundary.
constexpr std::array<SessionRegisterPair, 24> kWindows1200DpiSessionChanges{{
    {0x18, 0x01}, {0x1a, 0x30}, {0x1c, 0x20},
    {0x38, 0x2a}, {0x39, 0xf8},
    {0x52, 0x08}, {0x53, 0x0a}, {0x54, 0x00},
    {0x55, 0x02}, {0x56, 0x04}, {0x57, 0x06},
    {0x58, 0x21}, {0x59, 0x51}, {0x5a, 0xc0},
    {0x6c, 0x2d}, {0x6d, 0x00}, {0x70, 0x06}, {0x71, 0x07},
    {0x72, 0x08}, {0x73, 0x09}, {0x76, 0x00}, {0x80, 0xfa},
    {0xa8, 0x09}, {0x6a, 0x04}
}};

/**
 * @brief Windows session reference of @p profile: the 300-dpi reference,
 *        with the selected DPI600 or DPI1200 deltas applied when appropriate.
 * @throws std::logic_error If a profile change names an absent register.
 * @throws std::invalid_argument For an invalid E1 reference or unknown profile.
 */
template<typename E1Pair, std::size_t N>
std::array<SessionRegisterPair, 107> make_windows_session_reference(
    const std::array<E1Pair, N>& e1, SessionProfile profile)
{
    auto result = make_windows300_rgb_session_reference(e1);
    if (profile == SessionProfile::DPI300) return result;
    const auto apply = [&result](const SessionRegisterPair& change) {
        bool found = false;
        for (auto& pair : result)
            if (pair.address == change.address) { pair.value = change.value; found = true; }
        if (!found) throw std::logic_error("Session change outside the reference");
    };
    if (profile == SessionProfile::DPI600) {
        for (const auto& change : kWindows600DpiSessionChanges) apply(change);
    } else if (profile == SessionProfile::DPI1200) {
        for (const auto& change : kWindows1200DpiSessionChanges) apply(change);
    } else {
        throw std::invalid_argument("Unknown session profile");
    }

    return result;
}

/**
 * @brief The process-lifetime Windows session reference of @p profile,
 *        built once from the maintained E1 profile.
 *
 * Single shared source for the timing setup, the stage owner's guards and
 * the port's admission checks; values are logical targets, not USB writes.
 */
inline const std::array<SessionRegisterPair, 107>& windows_session_reference(SessionProfile profile)
{
    static const auto s300 = make_windows_session_reference(kE1RegisterProfile,
                                                            SessionProfile::DPI300);
    static const auto s600 = make_windows_session_reference(kE1RegisterProfile,
                                                            SessionProfile::DPI600);
    static const auto s1200 = make_windows_session_reference(kE1RegisterProfile,
                                                             SessionProfile::DPI1200);
    switch (profile) {
        case SessionProfile::DPI1200: return s1200;
        case SessionProfile::DPI600: return s600;
        case SessionProfile::DPI300: break;
    }

    return s300;
}

/**
 * @brief Windows session value of @p address for @p profile.
 * @throws std::logic_error If the session reference lacks the register.
 */
inline std::uint8_t windows_session_value(SessionProfile profile, std::uint8_t address)
{
    std::uint8_t value = 0;
    if (!gl845::find_register_value(windows_session_reference(profile), address, value))
        throw std::logic_error("Register absent from the Windows session reference");
    return value;
}

} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_SCAN_SESSION_REFERENCE_H
