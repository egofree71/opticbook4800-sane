// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Synthetic, offline test harness for the 300-dpi C++ reference.
 *
 * Raw sample bytes arrive via stdin solely for Python cross-language tests.
 * No scanner or USB access is possible from this executable.
 */
#include "opticbook4800_shading.h"

#include <cstdlib>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <vector>

using namespace opticbook4800;

static std::uint64_t digest(const ShadingReference& data)
{
    std::uint64_t value = UINT64_C(14695981039346656037);
    for (const auto& record : data.ordinary) {
        const std::uint16_t words[2] = {record.reference, record.gain};
        for (const auto word : words) {
            for (unsigned shift = 0; shift < 16; shift += 8) {
                value ^= (word >> shift) & 0xff;
                value *= UINT64_C(1099511628211);
            }
        }
    }
    return value;
}

int main(int argc, char* argv[])
{
    if (argc != 3) return 2;
    try {
        const std::string width_arg = argv[2];
        std::size_t consumed = 0;
        const unsigned long supplied_width = std::stoul(width_arg, &consumed);
        if (consumed != width_arg.size() || supplied_width > kCalibrationMaxWidthPixels) return 2;
        const auto width = static_cast<std::uint32_t>(supplied_width);
        const std::vector<std::uint8_t> raw(std::istreambuf_iterator<char>{std::cin},
                                             std::istreambuf_iterator<char>{});
        const std::size_t dark_bytes = static_cast<std::size_t>(width) * 3 * 32 * 2;
        if (std::string(argv[1]) == "dark") {
            const auto result = calculate_dark_shading(raw, width);
            std::cout << result.ordinary.size() << ' ' << result.unclassified_slots
                      << ' ' << digest(result) << '\n';
        } else if (std::string(argv[1]) == "bright") {
            if (raw.size() < dark_bytes) return 2;
            const std::vector<std::uint8_t> dark_raw(raw.begin(), raw.begin() + dark_bytes);
            const std::vector<std::uint8_t> bright_raw(raw.begin() + dark_bytes, raw.end());
            const auto dark = calculate_dark_shading(dark_raw, width);
            const auto result = calculate_bright_shading(bright_raw, dark);
            std::cout << result.ordinary.size() << ' ' << result.unclassified_slots
                      << ' ' << digest(result) << '\n';
        } else {
            return 2;
        }
        return 0;
    } catch (const std::invalid_argument&) {
        return 2;
    } catch (const std::out_of_range&) {
        return 2;
    }
}
