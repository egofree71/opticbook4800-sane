// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Offline AHB/bulk integration and fail-closed transport tests.
 */
#include "opticbook4800_image_usb.h"
#include "opticbook4800_acquisition.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {
using namespace opticbook4800;

void check(bool condition, const char* reason)
{
    if (!condition) throw std::runtime_error(reason);
}

MainImageReadReference reference_for(MainStartMode mode)
{
    MainStartSnapshot snapshot;
    for (const auto& r : kMainStart300Common) snapshot.add(r.address, r.value);
    for (const auto& r : main_start_mode_bytes(mode)) snapshot.add(r.address, r.value);
    return main_image_read_reference(snapshot, mode);
}

class FakeImagePort : public ImageUsbPort {
public:
    int control_calls = 0;
    int bulk_calls = 0;
    int control_result = 8;
    bool fail_bulk = false;
    bool throw_control = false;
    std::uint64_t produced = 0;

    int send_image_read(const std::uint8_t* descriptor, unsigned size,
                        unsigned timeout) override
    {
        ++control_calls;
        check(size == 8 && timeout == 2000, "Incorrect AHB size or timeout");
        const std::array<std::uint8_t, 4> address{{0, 0, 0, 0x10}};
        check(std::equal(address.begin(), address.end(), descriptor),
              "Incorrect AHB image base");
        if (throw_control) throw std::runtime_error("Simulated USB control error");
        return control_result;
    }

    ChunkRead receive_image(std::uint8_t* data, std::size_t capacity,
                            unsigned timeout) override
    {
        ++bulk_calls;
        check(capacity <= 65536 && timeout == 2000, "Unbounded USB bulk request");
        if (fail_bulk) return {ChunkStatus::FAILED, 0};
        const std::size_t count = std::min(capacity, static_cast<std::size_t>(8191));
        for (std::size_t i = 0; i < count; ++i)
            data[i] = static_cast<std::uint8_t>((produced + i) & 0xff);
        produced += count;
        return {ChunkStatus::OK, count};
    }
};

void complete(MainStartMode mode)
{
    auto reference = reference_for(mode);
    FakeImagePort port;
    MainImageUsbBridge bridge(port);
    MainImageBulkSource source(bridge, reference);
    const auto frame = main_start_frame(mode);
    check(static_cast<std::uint64_t>(frame.width_pixels) * frame.raw_lines *
          frame.bytes_per_pixel == reference.declared_bytes, "Captured raw budget differs");
    FrameAcquisition scan(source, reference.declared_bytes);
    check(bridge.arm(source, reference), "Valid AHB request not accepted");
    check(!bridge.arm(source, reference) && port.control_calls == 1,
          "Duplicate AHB request issued");
    std::vector<std::uint8_t> row(65536);
    std::uint64_t cursor = 0;
    while (cursor < reference.declared_bytes) {
        const auto count = static_cast<std::size_t>(std::min<std::uint64_t>(
            row.size(), reference.declared_bytes - cursor));
        check(scan.read_exact(count, row.data()), "Full frame failed through USB bridge");
        for (std::size_t i = 0; i < count; ++i)
            check(row[i] == static_cast<std::uint8_t>((cursor + i) & 0xff),
                  "Frame byte order damaged");
        cursor += count;
    }
    check(scan.state() == AcquisitionState::COMPLETE && source.remaining_bytes() == 0 &&
          port.produced == reference.declared_bytes && port.bulk_calls > 1,
          "Complete frame was not bounded exactly");
}

void failures()
{
    const auto reference = reference_for(MainStartMode::GRAY);
    std::array<std::uint8_t, 512> buffer{};
    {
        FakeImagePort port;
        MainImageUsbBridge bridge(port);
        MainImageBulkSource source(bridge, reference);
        check(source.read(buffer.data(), buffer.size()).status == ChunkStatus::FAILED &&
              port.bulk_calls == 0, "Unarmed source read USB");
        check(bridge.read_bulk(0x82, buffer.data(), buffer.size(), 2000).status ==
              ChunkStatus::FAILED && port.bulk_calls == 0,
              "Wrong endpoint reached USB");
    }
    for (int scenario = 0; scenario != 3; ++scenario) {
        FakeImagePort port;
        port.control_result = scenario == 0 ? -7 : scenario == 1 ? 6 : 8;
        port.throw_control = scenario == 2;
        MainImageUsbBridge bridge(port);
        MainImageBulkSource source(bridge, reference);
        check(!bridge.arm(source, reference), "Failed control request accepted");
        check(!bridge.arm(source, reference) && port.control_calls == 1,
              "Failed control request retried");
        check(source.read(buffer.data(), buffer.size()).status == ChunkStatus::FAILED &&
              port.bulk_calls == 0, "Bulk read after failed control request");
    }
    {
        FakeImagePort port;
        MainImageUsbBridge bridge(port);
        MainImageBulkSource source(bridge, reference);
        const auto rgb_reference = reference_for(MainStartMode::RGB);
        check(!bridge.arm(source, rgb_reference) && port.control_calls == 0,
              "Source/header mismatch sent USB before validation");
    }
    {
        FakeImagePort port;
        MainImageUsbBridge bridge(port);
        MainImageBulkSource source(bridge, reference);
        auto wrong = reference;
        wrong.ahb_address = 0x20000000;
        check(!bridge.arm(source, wrong) && port.control_calls == 0,
              "Malformed reference sent USB request");
    }
    {
        FakeImagePort port;
        MainImageUsbBridge bridge(port);
        MainImageBulkSource source(bridge, reference);
        check(bridge.arm(source, reference), "Setup for fail-bulk rejected");
        port.fail_bulk = true;
        check(source.read(buffer.data(), buffer.size()).status == ChunkStatus::FAILED,
              "Bulk failure not propagated");
        check(source.read(buffer.data(), buffer.size()).status == ChunkStatus::FAILED &&
              port.bulk_calls == 1, "Failed bulk retried");
    }
}
} // namespace

int main()
{
    complete(opticbook4800::MainStartMode::RGB);
    complete(opticbook4800::MainStartMode::GRAY);
    complete(opticbook4800::MainStartMode::BINARY);
    failures();
    std::cout << "OPTICBOOK4800_IMAGE_USB_BRIDGE_OK\n";
}
