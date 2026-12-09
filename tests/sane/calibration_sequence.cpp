// SPDX-License-Identifier: GPL-2.0-or-later

/** @file @brief Capture-derived shading upload framing and failure isolation. */
#include "opticbook4800_shading_usb.h"

#include <algorithm>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace opticbook4800;
namespace {
void require(bool ok, const char* message)
{
    if (!ok) throw std::runtime_error(message);
}

std::vector<std::uint8_t> rows(unsigned width, unsigned count, std::uint16_t value)
{
    std::vector<std::uint8_t> result(width * 3u * count * 2u);
    for (std::size_t i = 0; i < result.size(); i += 2) {
        result[i] = static_cast<std::uint8_t>(value);
        result[i + 1] = static_cast<std::uint8_t>(value >> 8);
    }
    return result;
}

struct Fake final : ShadingUsbPort {
    std::vector<char> stages;
    explicit Fake(unsigned width = 1452) : width_(width),
        dark(rows(width, 32, 1024)), bright(rows(width, 48, 40000)) {}
    unsigned width_;
    std::vector<std::uint8_t> dark;
    std::vector<std::uint8_t> bright;
    unsigned active = 0;
    unsigned uploads = 0;
    unsigned headers = 0;
    unsigned polls = 0;
    int fail_at = 0;  // 4: upload header, 8: upload acknowledgement.

    int send_shading_header(const std::uint8_t* data, unsigned size,
                            unsigned timeout) override {
        stages.push_back('H'); ++headers;
        const unsigned address = unsigned(data[0]) | unsigned(data[1]) << 8 |
                                 unsigned(data[2]) << 16 | unsigned(data[3]) << 24;
        require(size == 8 && timeout == 2000 && address == 0x10014000 &&
                headers <= 2, "Incorrect shading header");
        return fail_at == 4 ? 7 : 8;
    }
    int send_shading_bulk(const std::uint8_t* data, std::size_t n,
                          unsigned timeout) override {
        stages.push_back('U');
        const std::size_t logical = 4u * (width_ * 3u +
            2u * ((width_ * 3u) / 126u));
        require(data && n == ((logical + 511) / 512) * 512 &&
                timeout == 2000, "Wrong shading payload");
        // First ordinary record is 1024/8192 for the dark table, and its
        // gain differs for the bright table (known input 40000).
        require(data[0] == 0 && data[1] == 4 &&
                (uploads == 0 ? (data[2] == 0 && data[3] == 0x20) : data[3] != 0x20),
                "Did not use the reconstructed shading table");
        return static_cast<int>(n);
    }
    bool read_upload_status(std::uint8_t& value) override {
        ++polls;
        if (fail_at == 8) return false;
        value = polls % 2 == 1 ? 0x0a : 0x02;
        if (value == 0x02) ++uploads;
        return true;
    }
    void pause_ms(unsigned duration) override {
        require(duration == 2, "Wrong acknowledgement poll delay");
    }
};

void writer_round_trip()
{
    for (unsigned width : {1342u, 1452u, 2550u}) {
        Fake fake(width);
        const auto dr = calculate_dark_shading(fake.dark, width);
        const auto br = calculate_bright_shading(fake.bright, dr);
        fake.active = 1;
        ShadingUsbWriter dark(fake);
        require(dark.upload(reconstruct_shading_upload(fake.dark, dr, ShadingStage::DARK), width),
                "Dark upload refused");
        fake.active = 2;
        ShadingUsbWriter bright(fake);
        require(bright.upload(reconstruct_shading_upload(fake.bright, br, ShadingStage::BRIGHT), width) &&
                fake.uploads == 2 && fake.headers == 2, "Bright upload refused");
    }
}

void writer_validation_before_io()
{
    Fake fake;
    ShadingUsbWriter writer(fake);
    ShadingUpload malformed;
    malformed.logical_bytes = 1;
    malformed.bulk_bytes.assign(512, 0);
    require(!writer.upload(malformed, 1452) && fake.headers == 0 &&
            !writer.upload(malformed, 1452), "Malformed table reached USB");
}
} // namespace

int main()
{
    try {
        writer_round_trip();
        writer_validation_before_io();
        std::cout << "OPTICBOOK4800_CALIBRATION_SEQUENCE_OK\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
