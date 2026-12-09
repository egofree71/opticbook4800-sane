// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Offline checks of capture-derived 300-dpi main-start snapshots.
 *
 * The test uses no USB, SANE device or motor interface. Its exact-match
 * values are a Windows evidence oracle, not a Linux scan-start recipe.
 */
#include "opticbook4800_scan_start_reference.h"
#include "scan_plan_fixture.h"
#include "opticbook4800_calibration.h"
#include "opticbook4800_timing_profile.h"

#include <cstddef>
#include <cstdint>
#include <iostream>
#include <stdexcept>

namespace {
using namespace opticbook4800;

void require(bool truth, const char* reason)
{
    if (!truth) throw std::runtime_error(reason);
}

MainStartSnapshot snapshot_for(MainStartMode mode)
{
    MainStartSnapshot snapshot;
    for (const auto& item : kMainStart300Common) snapshot.add(item.address, item.value);
    for (const auto& item : main_start_mode_bytes(mode))
        snapshot.add(item.address, item.value);
    return snapshot;
}

void check_reference_integrity()
{
    MainStartSnapshot unique;
    std::uint8_t previous = 0;
    for (const auto& entry : kMainStart300Common) {
        require(entry.address > previous, "Common register addresses not sorted/unique");
        previous = entry.address;
        unique.add(entry.address, entry.value);
    }
    for (const auto mode : {MainStartMode::RGB, MainStartMode::GRAY, MainStartMode::BINARY}) {
        previous = 0;
        for (const auto& entry : main_start_mode_bytes(mode)) {
            require(entry.address > previous, "Mode register addresses not sorted/unique");
            require(!unique.has(entry.address), "Mode/common overlap");
            previous = entry.address;
        }
        const auto frame = main_start_frame(mode);
        require(static_cast<std::uint64_t>(frame.width_pixels) * frame.raw_lines *
                    frame.bytes_per_pixel == frame.declared_bytes,
                "Captured frame byte count disagrees with geometry");
    }
    require(kMainStart300Common[0].address == 0x01 &&
            kMainStart300Common[0].value == 0x23,
            "Reference must retain captured scan-enable evidence");
    require(kMainStart300Common[1].address == 0x02 &&
            kMainStart300Common[1].value == 0x30,
            "Main start is not the earlier REG02=0x78 initialization batch");

    // Physically verified Linux subset must agree with the Windows snapshot,
    // even though the other Windows bytes are not authorized on hardware.
    const auto full = snapshot_for(MainStartMode::RGB);
    for (const auto& entry : kPartial300TimingReference)
        require(full.has(entry.address) && full.value(entry.address) == entry.value,
                "Main-start timing contradicts physically verified partial 300-dpi profile");
}

void check_comparisons()
{
    for (const auto mode : {MainStartMode::RGB, MainStartMode::GRAY, MainStartMode::BINARY}) {
        auto complete = snapshot_for(mode);
        require(compare_main_start(complete, mode).matches(),
                "A complete reference snapshot must match");
        require(compare_main_ready(complete, mode).mismatched == 1,
                "SCAN-enabled reference accepted before scan start");
        complete.add(0x01, 0x22);
        require(compare_main_ready(complete, mode).matches(),
                "A complete prepared image snapshot must match");
        require(compare_main_start(complete, mode).mismatched == 1,
                "SCAN-disabled snapshot accepted after scan start");
        complete.add(0x01, 0x23);
        // Unknown observations must not invent or modify the expected subset.
        complete.add(0xfe, 0x11);
        require(compare_main_start(complete, mode).matches(),
                "Unrelated observations are ignored");
    }
    // REG6C is pin-level GPIO readback, not the Windows output latch.
    auto pin_readback = snapshot_for(MainStartMode::RGB);
    pin_readback.add(0x6c, 0xdf);
    require(compare_main_start(pin_readback, MainStartMode::RGB).matches(),
            "Valid pin readback was mistaken for a GPIO output latch");
    auto before = snapshot_for(MainStartMode::GRAY);
    before.add(0x01, 0x22);
    before.add(0x39, 0xf8);
    require(compare_main_ready(before, MainStartMode::GRAY).mismatched == 1,
            "Incorrect motor/timing register accepted before start");
    MainStartSnapshot missing_ready;
    missing_ready.add(0x01, 0x22);
    require(compare_main_ready(missing_ready, MainStartMode::RGB).missing == 35,
            "Missing pre-start register evidence was silently filled");
    const auto mono = snapshot_for(MainStartMode::GRAY);
    require(compare_main_start(mono, MainStartMode::RGB).mismatched == 6,
            "RGB/monochrome register differences must be detected");
    MainStartSnapshot missing;
    missing.add(0x01, 0x23);
    const auto incomplete = compare_main_start(missing, MainStartMode::RGB);
    require(incomplete.missing == 35 && incomplete.mismatched == 0,
            "Missing evidence must not be treated as zero-valued registers");
    bool rejected = false;
    try { main_start_frame(static_cast<MainStartMode>(99)); }
    catch (const std::invalid_argument&) { rejected = true; }
    require(rejected, "Unknown capture mode must not default to monochrome");
    auto wrong = snapshot_for(MainStartMode::RGB);
    wrong.add(0x02, 0x78);
    wrong.add(0x39, 0xf8);
    const auto result = compare_main_start(wrong, MainStartMode::RGB);
    require(result.missing == 0 && result.mismatched == 2,
            "An earlier initialization or E1 period is not a main scan start");
}
}

int main()
{
    try {
        check_reference_integrity();
        check_comparisons();
        // Independent Windows positioning arithmetic: first calibration
        // feed, bright start lines, bright ramp, calibrated positioning.
        const struct { ScanProfile area; unsigned white_step, rgb, gray; } feeds[] = {
            {ScanProfile::FULL_PLATEN_100, 23, 322, 370},
            {ScanProfile::FULL_PLATEN_150, 8, 382, 430},
            {ScanProfile::FULL_PLATEN_300, 4, 398, 446},
            {ScanProfile::FULL_PLATEN_600, 2, 654, 702},
            {ScanProfile::FULL_PLATEN_1200, 1, 698, 742},
        };
        for (const auto& item : feeds) {
            const auto prefix = 2200 + 194 + 4 * item.white_step;
            require(fixture_scan_plan(item.area, MainStartMode::RGB).direct_steps == prefix + item.rgb &&
                    fixture_scan_plan(item.area, MainStartMode::GRAY).direct_steps == prefix + item.gray,
                    "Direct position differs from calibrated geometry");
        }
        require(!supports_calibration_reuse(ScanProfile::CAPTURED_CROP, MainStartMode::RGB) &&
                !supports_calibration_reuse(ScanProfile::FULL_PLATEN_300, MainStartMode::BINARY),
                "Historical profile incorrectly enables reuse");
        std::cout << "OPTICBOOK4800_SCAN_START_REFERENCE_OK\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Scan-start offline reference failure: " << error.what() << '\n';
        return 1;
    }
}
