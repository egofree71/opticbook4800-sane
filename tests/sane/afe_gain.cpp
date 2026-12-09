// SPDX-License-Identifier: GPL-2.0-or-later

/** @file @brief Minimal software-only checks of the AD9826 gain reference. */
#include "opticbook4800_afe_gain.h"

#include <cstdint>
#include <iostream>
#include <stdexcept>

using namespace opticbook4800;

namespace {
void check(bool valid, const char* message)
{
    if (!valid) throw std::runtime_error(message);
}
void expect_candidate(std::uint8_t current, std::uint16_t measured,
                      std::uint16_t target, std::uint8_t expected)
{
    std::uint8_t candidate = 255;
    check(estimate_afe_pga_code(current, measured, target, candidate),
          "Expected a valid gain candidate");
    check(candidate == expected, "Incorrect gain candidate");
}
void expect_rejection(std::uint8_t current, std::uint16_t measured,
                      std::uint16_t target)
{
    std::uint8_t candidate = 77;
    check(!estimate_afe_pga_code(current, measured, target, candidate),
          "Unsafe or unreachable target was accepted");
    check(candidate == 77, "Rejected estimate modified output");
}
}

int main()
{
    try {
        // Derived (arithmetic): SANE's zero-start reference, truncation.
        expect_candidate(0, 20000, 40000, 37);
        expect_candidate(0, 32768, 49152, 25);
        expect_candidate(0, 32000, 32000, 0);
        // A nonzero starting code must be accounted for, not treated as 0.
        expect_candidate(24, 15000, 20000, 36);
        expect_candidate(56, 20000, 20000, 56);
        expect_candidate(63, 30000, 30000, 63);
        // Policy: clipped, absent and unreachable measurements are rejected.
        expect_rejection(0, 0, 30000);
        expect_rejection(0, 65535, 30000);
        expect_rejection(0, 30000, 65535);
        expect_rejection(0, 30000, 0);
        expect_rejection(64, 20000, 30000);
        expect_rejection(0, 30000, 10000);
        expect_rejection(0, 100, 30000);
        expect_rejection(63, 10000, 30000);
        std::cout << "OPTICBOOK4800_AFE_GAIN_REFERENCE_OK\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
