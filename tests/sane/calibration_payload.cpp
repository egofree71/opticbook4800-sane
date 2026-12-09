// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Private-data-free command-line comparison harness for C++ shading payloads.
 *
 * Prints only geometry and FNV checksums; never sensor bytes.
 */
#include "opticbook4800_shading.h"

#include <cstdint>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <vector>

using namespace opticbook4800;

namespace {
std::uint64_t checksum(const std::vector<std::uint8_t>& bytes)
{
    std::uint64_t result = 14695981039346656037ull;
    for (auto byte : bytes)
        result = (result ^ byte) * 1099511628211ull;
    return result;
}
} // namespace

int main(int argc, char** argv)
{
    try {
        if (argc != 3) throw std::invalid_argument("Expected stage and width");
        const std::string stage = argv[1];
        const int width = std::stoi(argv[2]);
        if (width <= 0 || width > static_cast<int>(kCalibrationMaxWidthPixels))
            throw std::invalid_argument("Invalid width");
        std::vector<std::uint8_t> input(std::istreambuf_iterator<char>{std::cin}, {});
        ShadingUpload upload;
        if (stage == "dark") {
            const auto dark = calculate_dark_shading(input, width);
            upload = reconstruct_shading_upload(input, dark, ShadingStage::DARK);
        } else if (stage == "bright") {
            const std::size_t dark_size = static_cast<std::size_t>(width) * 3 * 32 * 2;
            if (input.size() < dark_size) throw std::invalid_argument("Missing dark rows");
            const std::vector<std::uint8_t> dark_raw(input.begin(), input.begin() + dark_size);
            const std::vector<std::uint8_t> bright_raw(input.begin() + dark_size, input.end());
            const auto dark = calculate_dark_shading(dark_raw, width);
            const auto bright = calculate_bright_shading(bright_raw, dark);
            upload = reconstruct_shading_upload(bright_raw, bright, ShadingStage::BRIGHT);
        } else {
            throw std::invalid_argument("Unrecognized stage");
        }
        auto logical = upload.bulk_bytes;
        logical.resize(upload.logical_bytes);
        std::cout << upload.logical_bytes << ' ' << upload.bulk_bytes.size() << ' '
                  << checksum(logical) << ' ' << checksum(upload.bulk_bytes) << '\n';
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
    return 0;
}
