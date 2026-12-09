// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Offline invariants for the hardware-observed ASIC timing subset.
 *
 * No SANE transport, USB controller or scanner command is linked.
 */
#include "opticbook4800_timing_profile.h"

#include <array>
#include <cstdint>
#include <iostream>
#include <stdexcept>

namespace {

using opticbook4800::TimingRegisterValue;
using opticbook4800::kE1TimingReference;
using opticbook4800::kPartial300TimingReference;

void require(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

template <std::size_t N>
void verify_safe_partial_image(const std::array<TimingRegisterValue, N>& image)
{
    require(image.size() == 9, "Expected the verified nine-register subset");
    std::uint8_t previous = 0;
    for (const auto& reg : image) {
        require(reg.address > previous, "Timing reference addresses must be unique and sorted");
        previous = reg.address;
        require(reg.address == 0x06 || reg.address == 0x38 || reg.address == 0x39 ||
                (reg.address >= 0x52 && reg.address <= 0x57),
                "Scan, motor, lamp, AFE data and GPIO registers are forbidden");
    }
}

void test_timing_reference()
{
    verify_safe_partial_image(kE1TimingReference);
    verify_safe_partial_image(kPartial300TimingReference);
    const std::uint8_t expected_e1[] = {0xf0, 0x2a, 0xf8, 0x01, 0x04, 0x06, 0x09, 0x0c, 0x0f};
    const std::uint8_t expected_300[] = {0x10, 0x0d, 0xac, 0x06, 0x08, 0x0a, 0x00, 0x02, 0x04};
    for (std::size_t i = 0; i < kE1TimingReference.size(); ++i) {
        require(kE1TimingReference[i].address == kPartial300TimingReference[i].address,
                "Partial 300-dpi state may only change the nine E1 timing addresses");
        require(kE1TimingReference[i].value == expected_e1[i],
                "E1 timing differs from physically measured register values");
        require(kPartial300TimingReference[i].value == expected_300[i],
                "300-dpi timing differs from physically measured register values");
    }
}

} // namespace

int main()
{
    try {
        test_timing_reference();
        std::cout << "OPTICBOOK4800_TIMING_PROFILE_OK\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Timing profile test failed: " << error.what() << '\n';
        return 1;
    }
}
