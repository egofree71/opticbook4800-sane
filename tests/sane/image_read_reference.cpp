// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Synthetic offline checks of Windows 300-dpi AHB image-read evidence.
 *
 * No USB access, motor control or hardware scan start is linked here.
 */
#include "opticbook4800_image_read_reference.h"

#include <array>
#include <cstdint>
#include <iostream>
#include <stdexcept>

namespace {
using namespace opticbook4800;

void require(bool condition, const char* reason)
{
    if (!condition) throw std::runtime_error(reason);
}

MainStartSnapshot complete(MainStartMode mode, ScanProfile area = ScanProfile::CAPTURED_CROP)
{
    MainStartSnapshot snapshot;
    for (const auto& entry : kMainStart300Common) snapshot.add(entry.address, entry.value);
    for (const auto& entry : main_start_mode_bytes(mode, area))
        snapshot.add(entry.address, entry.value);
    if (full_platen(area)) {
        // The full-area window (STRPIXEL 67, ENDPIXEL 2617 or, at 150 dpi,
        // 2619) and its DPISET are compared too.
        const bool half = area == ScanProfile::FULL_PLATEN_150;
        snapshot.add(0x25, 0x00);
        snapshot.add(0x30, 0x00);
        snapshot.add(0x31, 0x43);
        snapshot.add(0x32, 0x0a);
        snapshot.add(0x33, half ? 0x3b : 0x39);
        snapshot.add(0x2c, half ? 0x02 : 0x04);
        snapshot.add(0x2d, half ? 0x58 : 0xb0);
    }
    return snapshot;
}

void check_mode(MainStartMode mode, std::uint32_t bytes, std::uint8_t bufsel,
                std::uint32_t maxwd, std::uint8_t bank,
                ScanProfile area = ScanProfile::CAPTURED_CROP)
{
    const auto value = main_image_read_reference(complete(mode, area), mode, area);
    require(value.usb_value == 0x0082 && value.usb_index == 0x0008 &&
            value.ahb_address == 0x10000000 && value.bulk_in_endpoint == 0x81,
            "Wrong captured read-control signature");
    require(value.declared_bytes == bytes && value.reg20_bufsel == bufsel &&
            value.reg35_37_maxwd == maxwd && value.regf8_bank == bank,
            "Wrong raw image size or SDRAM capture context");
    const auto encoded = value.descriptor_bytes();
    const std::array<std::uint8_t, 8> expected{{
        0x00, 0x00, 0x00, 0x10,
        static_cast<std::uint8_t>(bytes & 0xff),
        static_cast<std::uint8_t>((bytes >> 8) & 0xff),
        static_cast<std::uint8_t>((bytes >> 16) & 0xff),
        static_cast<std::uint8_t>((bytes >> 24) & 0xff)
    }};
    require(encoded == expected, "AHB descriptor must encode little-endian words");
    // Observed main-image read: wIndex 0x08, AHB 0x10000000, exact byte budget.
    require(value.usb_index == 0x08 && value.ahb_address == 0x10000000 &&
            value.declared_bytes == bytes, "Observed main-image request header changed");
}

void check_refusals()
{
    bool rejected = false;
    try { main_image_read_reference(MainStartSnapshot{}, MainStartMode::RGB); }
    catch (const std::invalid_argument&) { rejected = true; }
    require(rejected, "Missing ASIC evidence was accepted");
    rejected = false;
    try { main_image_read_reference(complete(MainStartMode::GRAY), MainStartMode::RGB); }
    catch (const std::invalid_argument&) { rejected = true; }
    require(rejected, "Wrong source color mode was accepted");
    rejected = false;
    auto wrong = complete(MainStartMode::GRAY);
    wrong.add(0x27, 0);
    try { main_image_read_reference(wrong, MainStartMode::GRAY); }
    catch (const std::invalid_argument&) { rejected = true; }
    require(rejected, "Contradictory line count was accepted");
    rejected = false;
    try { main_image_read_reference(complete(MainStartMode::GRAY),
                                        static_cast<MainStartMode>(99)); }
    catch (const std::invalid_argument&) { rejected = true; }
    require(rejected, "Invalid image mode was accepted");
    // Full-platen gray: the crop gray evidence or a missing window refuses.
    rejected = false;
    try { main_image_read_reference(complete(MainStartMode::GRAY), MainStartMode::GRAY,
                                        ScanProfile::FULL_PLATEN_300); }
    catch (const std::invalid_argument&) { rejected = true; }
    require(rejected, "Cropped gray evidence accepted for the full platen");
    rejected = false;
    auto no_window = MainStartSnapshot{};
    for (const auto& entry : kMainStart300Common) no_window.add(entry.address, entry.value);
    for (const auto& entry : kMainStart300MonoFull) no_window.add(entry.address, entry.value);
    try { main_image_read_reference(no_window, MainStartMode::GRAY,
                                        ScanProfile::FULL_PLATEN_300); }
    catch (const std::invalid_argument&) { rejected = true; }
    require(rejected, "Full-platen gray accepted without its window registers");
    rejected = false;
    try { main_image_read_reference(complete(MainStartMode::RGB,
                                                 ScanProfile::FULL_PLATEN_300),
                                        MainStartMode::GRAY, ScanProfile::FULL_PLATEN_300); }
    catch (const std::invalid_argument&) { rejected = true; }
    require(rejected, "Full-platen RGB evidence accepted for gray");
}
}

int main()
{
    try {
        check_mode(MainStartMode::RGB, 8341872, 0x35, 0x000b0a, 0x05);
        check_mode(MainStartMode::GRAY, 2764520, 0x12, 0x001fd6, 0x23);
        check_mode(MainStartMode::BINARY, 2764520, 0x12, 0x001fd6, 0x23);
        check_mode(MainStartMode::RGB, 26950950, 0x64, 0x000ba1, 0x05,
                   ScanProfile::FULL_PLATEN_300);
        check_mode(MainStartMode::GRAY, 8953050, 0x22, 0x00206d, 0x23,
                   ScanProfile::FULL_PLATEN_300);
        // Observed (USB, full-size 150-dpi color) and derived gray.
        check_mode(MainStartMode::RGB, 13486044, 0x32, 0x000b02, 0x05,
                   ScanProfile::FULL_PLATEN_150);
        check_mode(MainStartMode::GRAY, 4480036, 0x11, 0x001fce, 0x23,
                   ScanProfile::FULL_PLATEN_150);
        // A 300-dpi DPISET with the 150-dpi profile is refused.
        auto wrong_dpiset = complete(MainStartMode::RGB, ScanProfile::FULL_PLATEN_150);
        wrong_dpiset.add(0x2c, 0x04);
        wrong_dpiset.add(0x2d, 0xb0);
        bool refused = false;
        try { main_image_read_reference(wrong_dpiset, MainStartMode::RGB,
                                            ScanProfile::FULL_PLATEN_150); }
        catch (const std::invalid_argument&) { refused = true; }
        require(refused, "150-dpi profile accepted with DPISET 1200");
        check_refusals();
        std::cout << "OPTICBOOK4800_IMAGE_READ_REFERENCE_OK\n";
    } catch (const std::exception& error) {
        std::cerr << "Image-read reference failure: " << error.what() << '\n';
        return 1;
    }
}
