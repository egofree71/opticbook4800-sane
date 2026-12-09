// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Validates capture-derived external AFE and ASIC reference evidence offline.
 *
 * No libusb, SANE device transport, motor command or register writer is used.
 */
#include "opticbook4800_afe_reference.h"

#include <cstdint>
#include <iostream>
#include <stdexcept>

namespace {
using namespace opticbook4800;

void require(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

MainStartSnapshot asic_reference(MainStartMode mode)
{
    MainStartSnapshot snapshot;
    for (const auto& byte : kMainStart300Common)
        snapshot.add(byte.address, byte.value);
    for (const auto& byte : main_start_mode_bytes(mode))
        snapshot.add(byte.address, byte.value);
    return snapshot;
}

AfeWriteSnapshot afe_reference(MainStartMode mode)
{
    AfeWriteSnapshot snapshot;
    for (const auto& word : main_start_300_afe_words(mode))
        snapshot.add(word.address, word.value);
    return snapshot;
}

void check_reference()
{
    for (const auto mode : {MainStartMode::RGB, MainStartMode::GRAY, MainStartMode::BINARY}) {
        const auto& words = main_start_300_afe_words(mode);
        for (std::size_t i = 0; i < words.size(); ++i) {
            require(words[i].address == i, "AFE addresses must be ordered and unique");
            require(words[i].value <= 0x01ff, "AFE references must remain 9-bit words");
        }
        require(compare_main_acquisition_300(asic_reference(mode),
                afe_reference(mode), mode).matches_reference(),
                "Complete synthetic acquisition evidence must match the capture reference");
    }
    require(kMainStart300RgbAfe[5].value == 0x105 &&
            kMainStart300RgbAfe[7].value == 0x00e,
            "RGB reference must represent final calibration writes");
    require(kMainStart300MonoAfe[5].value == 0x106 &&
            kMainStart300MonoAfe[7].value == 0x010,
            "Mono reference must represent the final non-RGB settings");
    require(kMainStart300RgbAfe[0].value == 0x070 &&
            kMainStart300RgbAfe[1].value == 0x080,
            "Initial AFE words remain in the captured final image");
}

void check_fail_closed()
{
    const auto rgb = afe_reference(MainStartMode::RGB);
    const auto mono = compare_main_start_300_afe(rgb, MainStartMode::GRAY);
    require(mono.missing == 0 && mono.mismatched == 2,
            "RGB and mono final AFE words differ at addresses 5 and 7");

    AfeWriteSnapshot missing;
    missing.add(0, 0x070);
    auto partial = compare_main_start_300_afe(missing, MainStartMode::RGB);
    require(partial.missing == 7 && partial.mismatched == 0,
            "Absent AFE evidence must not become zero");
    bool rejected = false;
    try { missing.value(7); }
    catch (const std::out_of_range&) { rejected = true; }
    require(rejected, "Unread AFE evidence should not have a default value");

    for (const auto item : {AfeReferenceWord{0, 0x0200}, AfeReferenceWord{8, 0x0001}}) {
        rejected = false;
        try { missing.add(item.address, item.value); }
        catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "Invalid 9-bit write evidence must be refused");
    }
    require(!missing.has(8), "Out-of-bounds AFE address must not be present");

    auto with_bad_afe = afe_reference(MainStartMode::RGB);
    with_bad_afe.add(5, 0x106);
    auto pair = compare_main_acquisition_300(asic_reference(MainStartMode::RGB),
                                              with_bad_afe, MainStartMode::RGB);
    require(pair.asic.matches() && pair.afe.mismatched == 1 &&
            !pair.matches_reference(), "ASIC-only match must not hide mismatched AFE evidence");

    MainStartSnapshot missing_asic;
    pair = compare_main_acquisition_300(missing_asic,
                                        afe_reference(MainStartMode::RGB),
                                        MainStartMode::RGB);
    require(pair.asic.missing == 36 && pair.afe.matches() &&
            !pair.matches_reference(), "AFE-only match must not hide missing ASIC evidence");

    rejected = false;
    try { main_start_300_afe_words(static_cast<MainStartMode>(99)); }
    catch (const std::invalid_argument&) { rejected = true; }
    require(rejected, "Unknown mode must not fall back to mono AFE settings");
}
} // namespace

int main()
{
    try {
        check_reference();
        check_fail_closed();
        std::cout << "OPTICBOOK4800_AFE_REFERENCE_OK\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
