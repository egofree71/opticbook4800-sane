// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_MOTOR_TABLES_H
#define BACKEND_OPTICBOOK4800_MOTOR_TABLES_H

#include <array>
#include <cstdint>
#include <cstddef>
#include <vector>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace opticbook4800 {

/** @brief Motor-table family reconstructed from Windows USB captures.
 *
 * These are offline reference data, not permission to energize a motor.
 */
enum class MotorCurveKind { LOCK, RETURN, SLOW, HOME };

// Observed (USB; HARDWARE.md, motor curves): full little-endian 16-bit
// period tables contain 1024 words; slot 2 receives only the 256-word prefix.
constexpr unsigned kMotorTableWords = 1024;
constexpr unsigned kMotorPrefixWords = 256;
constexpr unsigned kMotorTableBytes = 2048;
constexpr unsigned kMotorPrefixBytes = 512;
// Software policy: per-transfer timeout of referencing/recovery table writes (ms).
constexpr unsigned kReferenceMotorUploadTimeoutMs = 1000;
// Observed (USB; HARDWARE.md, AHB layout): slots 0..2 are scan curves,
// slots 3..4 are fast feed/return. The first slot shares an address with
// the scan-read buffer but is a different transfer purpose.
constexpr std::array<std::uint32_t, 5> kMotorSlotAddresses{{
    0x10000000u, 0x10004000u, 0x10008000u, 0x1000c000u, 0x10010000u
}};
// Derived (binary analysis + USB; HARDWARE.md, motor-table reconstruction):
// period numerator and first-entry rate in the reconstructed SLOW/RETURN
// equations. Preserve truncation of rates before reciprocal division.
constexpr unsigned kSlowReturnPeriodNumerator = 3333333;
constexpr unsigned kLockHomePeriodNumerator = 2500000;
constexpr unsigned kFirstRatePercent = 40;
// Software policy: supported plateau periods in table ticks; covers the
// observed Reflection calibration caps and calculated main scan plans.
constexpr std::uint16_t kMinCurvePeriod = 437;
constexpr std::uint16_t kMaxCurvePeriod = 11000;

/** Uncapped SLOW periods, shared by the pure scan planner and USB table generator.
 * The order of integer truncation is verified against the captured curves.
 */
inline const std::array<std::uint16_t, kMotorTableWords>& slow_curve_base()
{
    static const auto periods = [] {
        std::array<std::uint32_t, kMotorTableWords> speeds{};
        std::array<std::uint16_t, kMotorTableWords> result{};

        // Derived (binary analysis; Curve=(40,8000,170), 2*8000).
        constexpr double kSlowRate = 16000.0;
        constexpr double kSlowShape = 170.0;
        constexpr double kLastIndex = static_cast<double>(kMotorTableWords - 1);
        for (std::size_t i = 1; i < speeds.size(); ++i)
            speeds[i] = static_cast<std::uint32_t>(kSlowRate *
                std::exp(std::log(static_cast<double>(i) / kLastIndex) * (100.0 / kSlowShape)));
        speeds[0] = std::max<std::uint32_t>(1u, speeds[1] * kFirstRatePercent / 100u);
        for (std::size_t i = 0; i < result.size(); ++i)
            result[i] = static_cast<std::uint16_t>(kSlowReturnPeriodNumerator / speeds[i]);
        return result;
    }();
    return periods;
}

/** Main and bright caps covered by the reconstructed Reflection plan. */
inline std::array<std::uint16_t, kMotorTableWords> capped_scan_curve(std::uint16_t cap)
{
    if (cap < kMinCurvePeriod || cap > kMaxCurvePeriod)
        throw std::invalid_argument("Scan curve cap outside the Reflection envelope");
    auto result = slow_curve_base();
    const auto first = std::find_if(result.begin(), result.end(),
                                   [cap](std::uint16_t p) { return p <= cap; });
    std::fill(first == result.end() ? result.end() - 1 : first, result.end(), cap);
    return result;
}

/** @brief Generate 1024 GL845 motor periods using the verified integer order.
 *
 * LOCK is the first LockPosition profile. RETURN is the subsequent fast
 * curve. HOME is the vendor recovery curve: the RETURN family with the
 * LOCK numerator (27173 ... 183; all 1024 entries match the observed
 * off-HOME recovery slot-3/4 upload; see HARDWARE.md). SLOW applies
 * the cap specified by @p slow_limit, 437..11000, including the dynamic
 * main-acquisition limits calculated by ScanPlan. The calibration caps
 * and generated curves retain their capture-backed values.
 */
std::array<std::uint16_t, kMotorTableWords> motor_curve(MotorCurveKind kind,
                                            std::uint16_t slow_limit = kMinCurvePeriod);

/** @brief Encode the motor period words as little-endian USB bulk bytes. */
std::vector<std::uint8_t> motor_curve_bytes(const std::array<std::uint16_t, kMotorTableWords>& curve,
                                            std::size_t words = kMotorTableWords);

struct MotorFeed {
    std::uint8_t reg6a; ///< First-stage step count (max 255).
    std::uint32_t feedl; ///< Remaining motor quarter-steps (20-bit register).
};

/** REG6A for the supported REG9D=0x04 feed selector (eight quarter-steps/group). */
constexpr std::uint8_t motor_feed_reg6a(std::uint32_t steps) noexcept
{
    return static_cast<std::uint8_t>(steps / 8u > 255u ? 255u : steps / 8u);
}

/** Arithmetic limit covering the full-page direct origin and scan envelope.
 * The scan plan imposes a stricter, profile-specific mechanical bound.
 * Datasheet (GL845 rev. 1.02, p. 42): FEEDL[19:0] must not be zero.
 */
inline bool motor_feed_encodable(std::uint64_t steps) noexcept
{
    return steps > 0 && steps <= 32000 && (steps > 2040 || steps % 8 != 0);
}

/** @brief Reproduce the documented GL845 first-move step split.
 *
 * Only the validated E1 REG9D=0x04 selector is accepted by this helper.
 * This calculation does not independently establish travel distance.
 */
MotorFeed split_motor_feed(std::uint32_t quarter_steps, std::uint8_t reg9d);

} // namespace opticbook4800
#endif
