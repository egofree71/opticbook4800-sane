// SPDX-License-Identifier: GPL-2.0-or-later

/** @file @brief Preliminary geometry bounds and AFE word serialization. */
#include "opticbook4800_calibration_usb.h"
#include "opticbook4800_afe_usb.h"

#include <algorithm>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <vector>

using namespace opticbook4800;
namespace {
void require(bool ok, const char* msg) { if (!ok) throw std::runtime_error(msg); }

struct Fake final : CalibrationUsbPort,
                    AfeUsbPort {
    unsigned heads = 0;
    unsigned reads = 0;
    unsigned afe_writes = 0;
    int send_calibration_read(const std::uint8_t*, unsigned, unsigned) override {
        ++heads; return -1;
    }
    ChunkRead receive_calibration(std::uint8_t*, std::size_t, unsigned) override {
        ++reads; return {ChunkStatus::FAILED, 0};
    }
    int send_afe_batch(const std::uint8_t* pairs, unsigned length,
                       unsigned timeout) override {
        ++afe_writes;
        require(length == 6 && timeout == 2000 &&
                pairs[0] == 0x51 && pairs[1] == 5 &&
                pairs[2] == 0x3a && pairs[3] == 1 &&
                pairs[4] == 0x3b && pairs[5] == 5,
                "Wrong 9-bit AFE serialization");
        return 6;
    }
};

void geometry_bounds()
{
    Fake bad;
    CalibrationUsbReadSource one(bad, CalibrationReadStage::PRELIMINARY_ONE_LINE,
                                     512);
    require(one.expected_bytes() == 3072, "Wrong one-line byte count");
    bool rejected = false;
    try { CalibrationUsbReadSource other(bad,
        CalibrationReadStage::PRELIMINARY_ONE_LINE, 1452); }
    catch (const std::invalid_argument&) { rejected = true; }
    require(rejected && bad.heads == 0 && bad.reads == 0, "Unobserved line width permitted");
}
void afe_frames()
{
    Fake fake;
    AfeUsbWriter writer(fake);
    require(writer.write(5, 0x105) && writer.attempted() &&
            !writer.write(5, 0x105) && fake.afe_writes == 1,
            "AFE retry or framing error");
    AfeUsbWriter invalid(fake);
    require(!invalid.write(8, 0x105) && fake.afe_writes == 1 &&
            !invalid.write(5, 0x105), "Invalid AFE reached USB");
    AfeUsbWriter high(fake);
    require(!high.write(5, 0x200) && fake.afe_writes == 1,
            "Invalid AFE 9-bit value accepted");
}
} // namespace

int main()
{
    try {
        geometry_bounds();
        afe_frames();
        std::cout << "OPTICBOOK4800_PRELIMINARY_AFE_OK\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
