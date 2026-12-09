// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Offline integration of the main-image bulk reader and scan lifecycle.
 *
 * All USB replies are synthetic, including interruptions and short reads.
 * No device access, motor movement, SANE registration or acquisition start.
 */
#include "opticbook4800_bulk_source.h"
#include "opticbook4800_acquisition.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {
using namespace opticbook4800;

void require(bool value, const char* message)
{
    if (!value) throw std::runtime_error(message);
}

MainImageReadReference reference_for(MainStartMode mode)
{
    // Synthetic snapshot matching the capture-derived register oracle.
    MainStartSnapshot snapshot;
    for (const auto& r : kMainStart300Common) snapshot.add(r.address, r.value);
    for (const auto& r : main_start_mode_bytes(mode)) snapshot.add(r.address, r.value);
    return main_image_read_reference(snapshot, mode);
}

MainImageReadCompletion completion_for(const MainImageReadReference& r)
{
    return {0x40, 0x04, r.usb_value, r.usb_index, r.descriptor_bytes(), true};
}

class FakeBulk : public BulkInTransport {
public:
    enum class Response { NORMAL, ZERO, OVERSIZE, FAILURE, THROW };
    std::size_t max_seen = 0;
    std::size_t calls = 0;
    std::size_t total_bytes = 0;
    Response response = Response::NORMAL;

    ChunkRead read_bulk(std::uint8_t ep, std::uint8_t* dest,
                        std::size_t capacity, unsigned timeout) override
    {
        require(ep == 0x81 && capacity <= 65536 && timeout == 2000,
                "Unexpected bulk endpoint, size or timeout");
        ++calls;
        max_seen = std::max(max_seen, capacity);
        if (response == Response::THROW) throw std::runtime_error("Synthetic USB disconnect");
        if (response == Response::ZERO) return {ChunkStatus::OK, 0};
        if (response == Response::OVERSIZE) return {ChunkStatus::OK, capacity + 1};
        if (response == Response::FAILURE) return {ChunkStatus::FAILED, 0};
        // Deliberately fragment each successful USB response, including
        // reads which cross the 64-KiB and scanline boundaries.
        const auto bytes = std::min(capacity, static_cast<std::size_t>(7001));
        for (std::size_t i = 0; i < bytes; ++i)
            dest[i] = static_cast<std::uint8_t>((total_bytes + i) & 0xff);
        total_bytes += bytes;
        return {ChunkStatus::OK, bytes};
    }
};

void test_full_frame(MainStartMode mode)
{
    auto ref = reference_for(mode);
    FakeBulk device;
    MainImageBulkSource bulk(device, ref);
    const auto frame = main_start_frame(mode);
    require(static_cast<std::uint64_t>(frame.width_pixels) * frame.raw_lines *
            frame.bytes_per_pixel == ref.declared_bytes, "Captured raw budget differs");
    FrameAcquisition scan(bulk, ref.declared_bytes);
    require(bulk.confirm_image_request(completion_for(ref)), "Valid header rejected");

    std::vector<std::uint8_t> bytes(65536);
    std::uint64_t total = 0;
    while (total < ref.declared_bytes) {
        const auto size = static_cast<std::size_t>(std::min<std::uint64_t>(
            bytes.size(), ref.declared_bytes - total));
        require(scan.read_exact(size, bytes.data()), "Fragmented raw scan read failed");
        for (std::size_t i = 0; i < size; ++i)
            require(bytes[i] == static_cast<std::uint8_t>((total + i) & 0xff),
                    "Bulk frame payload became reordered");
        total += size;
    }
    require(scan.state() == AcquisitionState::COMPLETE &&
            scan.received_bytes() == ref.declared_bytes &&
            bulk.state() == BulkStreamState::COMPLETE &&
            bulk.remaining_bytes() == 0 &&
            device.total_bytes == ref.declared_bytes && device.calls > 1,
            "Declared 300-dpi image frame not completed exactly");
    require(!scan.read_exact(1, bytes.data()) && device.total_bytes == ref.declared_bytes,
            "Complete frame attempted an extra USB read");
}

void test_refusals()
{
    const auto ref = reference_for(MainStartMode::GRAY);
    std::array<std::uint8_t, 8192> bytes{};
    FakeBulk device;
    MainImageBulkSource not_armed(device, ref);
    require(not_armed.read(bytes.data(), bytes.size()).status == ChunkStatus::FAILED &&
            device.calls == 0, "Unarmed source must not call USB");

    for (int change = 0; change != 6; ++change) {
        FakeBulk failed_device;
        MainImageBulkSource bad(failed_device, ref);
        auto header = completion_for(ref);
        switch (change) {
        case 0: header.successful = false; break;
        case 1: header.request = 0x0c; break;
        case 2: header.index = 0; break;
        case 3: header.value = 0x83; break;
        case 4: header.data[3] ^= 1; break;
        case 5: header.data[4] ^= 1; break;
        }
        require(!bad.confirm_image_request(header) &&
                bad.state() == BulkStreamState::FAILED &&
                !bad.confirm_image_request(completion_for(ref)) &&
                bad.read(bytes.data(), bytes.size()).status == ChunkStatus::FAILED &&
                failed_device.calls == 0,
                "Incorrect AHB header must fail closed without USB bulk");
    }
    for (const auto response : {FakeBulk::Response::ZERO, FakeBulk::Response::OVERSIZE,
                                FakeBulk::Response::FAILURE}) {
        FakeBulk failed_device;
        failed_device.response = response;
        MainImageBulkSource source(failed_device, ref);
        require(source.confirm_image_request(completion_for(ref)), "Arm failure");
        require(source.read(bytes.data(), bytes.size()).status != ChunkStatus::OK &&
                source.read(bytes.data(), bytes.size()).status != ChunkStatus::OK &&
                failed_device.calls == 1, "USB error must stop further requests");
    }
    FakeBulk thrown;
    thrown.response = FakeBulk::Response::THROW;
    MainImageBulkSource source(thrown, ref);
    require(source.confirm_image_request(completion_for(ref)), "Arm failure");
    bool caught = false;
    try { source.read(bytes.data(), bytes.size()); }
    catch (const std::runtime_error&) { caught = true; }
    require(caught && source.state() == BulkStreamState::FAILED,
            "Transport exception must leave terminal source");
    auto unsupported = ref;
    unsupported.declared_bytes += 1;
    caught = false;
    try { MainImageBulkSource wrong(device, unsupported); }
    catch (const std::invalid_argument&) { caught = true; }
    require(caught, "Unsupported raw byte count must fail before USB");
    unsupported = ref;
    unsupported.regf8_bank ^= 1;
    caught = false;
    try { MainImageBulkSource wrong(device, unsupported); }
    catch (const std::invalid_argument&) { caught = true; }
    require(caught, "Unsupported SDRAM bank selection must fail before USB");
    for (const auto max : {std::size_t(0), std::size_t(65537)}) {
        caught = false;
        try { MainImageBulkSource wrong(device, ref, max); }
        catch (const std::invalid_argument&) { caught = true; }
        require(caught, "Invalid per-request bound was accepted");
    }
}
} // namespace

int main()
{
    try {
        test_full_frame(MainStartMode::RGB);
        test_full_frame(MainStartMode::GRAY);
        test_full_frame(MainStartMode::BINARY);
        test_refusals();
        std::cout << "OPTICBOOK4800_BULK_SCAN_CANDIDATE_OK\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Candidate bulk scan failure: " << error.what() << '\n';
        return 1;
    }
}
