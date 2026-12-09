// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_TIMING_PROFILE_H
#define BACKEND_OPTICBOOK4800_TIMING_PROFILE_H

#include <array>
#include <cstdint>

namespace opticbook4800 {

/**
 * @file
 * @brief Offline reference for the two verified OpticBook 4800 timing states.
 *
 * The partial 300-dpi state was applied and restored on Linux hardware.
 * These nine register bytes are a data-only timing reference, not a
 * complete initialization or scan sequence.
 */

/** @brief Single ASIC register/value pair; never implies an executable write. */
struct TimingRegisterValue {
    std::uint8_t address;
    std::uint8_t value;
};

/** E1 line period (REG38-39); Windows 300 dpi uses 0x0DAC (see the partial reference). */
constexpr std::uint16_t kE1LinePeriod = 0x2af8;

/**
 * @brief A read-only nine-register image of the verified idle E1 timing.
 *
 * The array is sorted by ascending ASIC register address; it is not the
 * USB transfer order used to establish the device state.
 */
constexpr std::array<TimingRegisterValue, 9> kE1TimingReference{{
    {0x06, 0xf0}, {0x38, 0x2a}, {0x39, 0xf8},
    {0x52, 0x01}, {0x53, 0x04}, {0x54, 0x06},
    {0x55, 0x09}, {0x56, 0x0c}, {0x57, 0x0f}
}};

/**
 * @brief A read-only nine-register image of the verified partial 300-dpi state.
 *
 * Timing only: excludes scan enable, motor, lamp, reset, GPIO, AFE, SDRAM
 * and calibration controls. This reference is insufficient to start a scan.
 */
constexpr std::array<TimingRegisterValue, 9> kPartial300TimingReference{{
    {0x06, 0x10}, {0x38, 0x0d}, {0x39, 0xac},
    {0x52, 0x06}, {0x53, 0x08}, {0x54, 0x0a},
    {0x55, 0x00}, {0x56, 0x02}, {0x57, 0x04}
}};

} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_TIMING_PROFILE_H
