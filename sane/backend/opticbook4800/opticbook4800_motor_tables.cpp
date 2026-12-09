// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/**
 * @file
 * @brief Pure GL845 motor-curve generator and bounded feed-distance split.
 *
 * See HARDWARE.md (motor-table reconstruction).
 * No hardware I/O or safety authorization is present.
 */
#include "opticbook4800_motor_tables.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace opticbook4800 {

std::array<std::uint16_t, kMotorTableWords> motor_curve(MotorCurveKind kind,
                                            std::uint16_t slow_limit)
{
    if (kind != MotorCurveKind::LOCK && kind != MotorCurveKind::RETURN &&
        kind != MotorCurveKind::SLOW && kind != MotorCurveKind::HOME)
        throw std::invalid_argument("Unknown motor curve family");
    if (kind == MotorCurveKind::SLOW) return capped_scan_curve(slow_limit);
    const bool lock = kind == MotorCurveKind::LOCK;

    // HOME recovery: RETURN shape and speed divisor, LOCK numerator.
    const bool home = kind == MotorCurveKind::HOME;

    // Vendor INI (LockCurve/Curve and MotorBackRatio); these are the
    // parameters of the reconstructed formula, not physical speeds.
    constexpr unsigned kLockBaseRate = 4000;
    constexpr unsigned kReturnBaseRate = 8000;
    constexpr unsigned kLockShape = 220;
    constexpr unsigned kReturnShape = 170;
    constexpr unsigned kReturnRatioPercent = 85;
    const unsigned b = lock ? kLockBaseRate : kReturnBaseRate;
    const unsigned c = lock ? kLockShape : kReturnShape;
    const unsigned ratio = kReturnRatioPercent;
    const unsigned effective_b = (b * 2 * ratio) / 100;
    const std::uint32_t k = (lock || home) ? kLockHomePeriodNumerator : kSlowReturnPeriodNumerator;
    std::array<std::uint32_t, kMotorTableWords> speeds{};
    for (std::size_t i = 1; i < speeds.size(); ++i) {
        // Truncation occurs before the subsequent reciprocal division. This
        // exact order was checked against captured 300-dpi motor bulk bytes.
        const double speed = static_cast<double>(effective_b) *
                             std::exp(std::log(static_cast<double>(i) / static_cast<double>(kMotorTableWords - 1)) *
                                      (100.0 / static_cast<double>(c)));
        speeds[i] = static_cast<std::uint32_t>(speed);
        if (speeds[i] == 0) throw std::runtime_error("Zero motor-curve divisor");
    }

    speeds[0] = std::max<std::uint32_t>(1u, (speeds[1] * kFirstRatePercent) / 100u);
    std::array<std::uint16_t, kMotorTableWords> result{};
    for (std::size_t i = 0; i < result.size(); ++i) {
        const auto period = k / speeds[i];
        if (period > 65535u || period == 0)
            throw std::runtime_error("Unrepresentable motor period");
        result[i] = static_cast<std::uint16_t>(period);
    }

    return result;
}

std::vector<std::uint8_t> motor_curve_bytes(const std::array<std::uint16_t, kMotorTableWords>& curve,
                                            std::size_t words)
{
    if (words != kMotorPrefixWords && words != kMotorTableWords)
        throw std::invalid_argument("Only observed motor-table lengths permitted");
    std::vector<std::uint8_t> bytes(2 * words);
    for (std::size_t i = 0; i < words; ++i) {
        bytes[2 * i] = static_cast<std::uint8_t>(curve[i]);
        bytes[2 * i + 1] = static_cast<std::uint8_t>(curve[i] >> 8);
    }

    return bytes;
}

MotorFeed split_motor_feed(std::uint32_t steps, std::uint8_t reg9d)
{
    if (reg9d != 0x04 || !motor_feed_encodable(steps))
        throw std::invalid_argument("Motor feed outside supported distance/selector");
    const std::uint32_t divisor = 2u * (1u << ((reg9d >> 1) & 7));
    const std::uint32_t n = motor_feed_reg6a(steps);
    const std::uint32_t feedl = steps - divisor * n;
    if (feedl == 0 || feedl > 0xfffffu)
        throw std::invalid_argument("Motor FEEDL cannot be zero or exceed 20 bits");
    return {static_cast<std::uint8_t>(n), feedl};
}

} // namespace opticbook4800
