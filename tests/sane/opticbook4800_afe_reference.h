// SPDX-License-Identifier: GPL-2.0-or-later

#ifndef BACKEND_OPTICBOOK4800_AFE_REFERENCE_H
#define BACKEND_OPTICBOOK4800_AFE_REFERENCE_H

/**
 * @file
 * @brief Offline reference of the external AFE state at 300-dpi main-scan start.
 *
 * Observed (USB, 300-dpi reference observations): the last completed writes to REG51/3A/3B
 * before the last REG01=0x23 are *different* from the first eight AFE writes.
 * The values below describe those final 9-bit words, not ASIC registers,
 * a validated AFE readback, or a safe Linux initialization sequence.
 * Neither this file nor its comparisons can communicate with hardware.
 */

#include "../../sane/backend/opticbook4800/opticbook4800_scan_owner.h"
#include "../../sane/backend/opticbook4800/opticbook4800_scan_start_reference.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <stdexcept>

namespace opticbook4800 {

/**
 * @brief Final external AFE words observed at the RGB 300-dpi main-image start.
 *
 * Observed (USB, 300 dpi RGB): calibration includes multiple preceding AFE
 * writes. These are last-written values, not values verified through REG50.
 */
constexpr std::array<AfeReferenceWord, 8> kMainStart300RgbAfe{{
    {0x00, 0x070}, {0x01, 0x080}, {0x02, 0x038}, {0x03, 0x02b},
    {0x04, 0x032}, {0x05, 0x105}, {0x06, 0x00d}, {0x07, 0x00e}
}};

/** @brief Final AFE words shared by the observed 300-dpi gray/B&W captures. */
constexpr std::array<AfeReferenceWord, 8> kMainStart300MonoAfe{{
    {0x00, 0x070}, {0x01, 0x080}, {0x02, 0x038}, {0x03, 0x02b},
    {0x04, 0x032}, {0x05, 0x106}, {0x06, 0x00d}, {0x07, 0x010}
}};

/**
 * @brief Returns one eight-word capture reference, not an AFE write plan.
 * @throws std::invalid_argument For an unsupported mode.
 */
inline const std::array<AfeReferenceWord, 8>& main_start_300_afe_words(MainStartMode mode)
{
    if (mode == MainStartMode::RGB) return kMainStart300RgbAfe;
    if (mode == MainStartMode::GRAY || mode == MainStartMode::BINARY)
        return kMainStart300MonoAfe;
    throw std::invalid_argument("Unsupported 300-dpi AFE mode");
}

/**
 * @brief Offline evidence of the last completed AFE writes in a trace.
 *
 * Does not represent REG46/47 readback, which returned zero on the real
 * Linux scanner even after an accepted AFE[0]=0x070 transfer. Adding a word
 * outside the 9-bit value range or eight-address range fails explicitly.
 */
class AfeWriteSnapshot {
public:
    /**
     * @param address External AFE register number, 0..7 inclusive.
     * @param word 9-bit completed write value, 0..511 inclusive.
     * @throws std::invalid_argument If address or word is out of range.
     */
    void add(std::uint8_t address, std::uint16_t word)
    {
        if (address >= words_.size() || word > 0x01ff)
            throw std::invalid_argument("Invalid AFE write evidence");
        present_[address] = true;
        words_[address] = word;
    }

    bool has(std::uint8_t address) const noexcept
    {
        return address < present_.size() && present_[address];
    }

    /** @throws std::out_of_range If the address has no captured write. */
    std::uint16_t value(std::uint8_t address) const
    {
        if (!has(address)) throw std::out_of_range("Missing AFE write evidence");
        return words_[address];
    }

private:
    std::array<bool, 8> present_{};
    std::array<std::uint16_t, 8> words_{};
};

/** @brief Missing and mismatching external AFE writes (not analog validation). */
struct AfeReferenceComparison {
    std::size_t missing = 0;
    std::size_t mismatched = 0;
    bool matches() const noexcept { return missing == 0 && mismatched == 0; }
};

/** @brief Compares completed AFE write evidence with one captured 300-dpi mode. */
inline AfeReferenceComparison compare_main_start_300_afe(
    const AfeWriteSnapshot& captured, MainStartMode mode)
{
    AfeReferenceComparison result;
    for (const auto& expected : main_start_300_afe_words(mode)) {
        if (!captured.has(expected.address)) ++result.missing;
        else if (captured.value(expected.address) != expected.value) ++result.mismatched;
    }
    return result;
}

/**
 * @brief Combined offline pre-start evidence of ASIC registers and AFE writes.
 *
 * A match means two capture-derived snapshots agree, NOT that the hardware
 * is ready to scan. No lamp, SDRAM/AHB, motor, calibration, or STOP/HOME
 * safety condition is evaluated by this comparison.
 */
struct MainAcquisitionEvidenceComparison {
    MainStartComparison asic;
    AfeReferenceComparison afe;

    bool matches_reference() const noexcept { return asic.matches() && afe.matches(); }
};

/** @brief Checks both kinds of recorded evidence without generating commands. */
inline MainAcquisitionEvidenceComparison compare_main_acquisition_300(
    const MainStartSnapshot& asic, const AfeWriteSnapshot& afe, MainStartMode mode)
{
    return {compare_main_start(asic, mode), compare_main_start_300_afe(afe, mode)};
}

} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_AFE_REFERENCE_H
