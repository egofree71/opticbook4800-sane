// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Offline checks for the shared Windows 300-dpi session reference.
 */
#include "../../sane/backend/opticbook4800/opticbook4800_e1_profile.h"
#include "../../sane/backend/opticbook4800/opticbook4800_scan_session_reference.h"

#include <array>
#include <cstdint>
#include <cstdio>
#include <stdexcept>

using namespace opticbook4800;

int main()
{
    const auto session = make_windows300_rgb_session_reference(kE1RegisterProfile);
    std::array<bool, 256> seen{};
    unsigned differences = 0;
    for (const auto& pair : session) {
        if (seen[pair.address] || pair.address == 0x0e || pair.address == 0x0f)
            return 1;
        seen[pair.address] = true;
        std::printf("REG %02x %02x\n", pair.address, pair.value);
    }
    for (const auto& before : kE1RegisterProfile) {
        for (const auto& after : session)
            if (before.address == after.address && before.value != after.value)
                ++differences;
    }
    if (differences != 26 || session.size() != 107) return 2;
    for (std::size_t i = 0; i < kWindowsAfeInitialWords.size(); ++i) {
        if (kWindowsAfeInitialWords[i] > 0x1ff) return 3;
        std::printf("AFE %02x %03x\n", static_cast<unsigned>(i),
                    kWindowsAfeInitialWords[i]);
    }
    auto bad = kE1RegisterProfile;
    for (auto& pair : bad)
        if (pair.address == 0x02) pair.value = 0x78;
    try {
        make_windows300_rgb_session_reference(bad);
        return 4;
    } catch (const std::invalid_argument&) {
        // A scan-session motor-power value must never become the E1 baseline.
    }
    bad = kE1RegisterProfile;
    bad[0].address = bad[1].address;
    try {
        make_windows300_rgb_session_reference(bad);
        return 5;
    } catch (const std::invalid_argument&) {
        // Duplicate addresses are not silently overwritten.
    }
    std::puts("OPTICBOOK4800_SESSION300_REFERENCE_OK");
    return 0;
}
