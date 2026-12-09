// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Offline calibration AHB framing and end-to-end two-stage reception.
 */
#include "opticbook4800_calibration_usb.h"

#include <algorithm>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <vector>

using namespace opticbook4800;

namespace {
void require(bool ok, const char* message)
{
    if (!ok) throw std::runtime_error(message);
}

class FakeUsb final : public CalibrationUsbPort {
public:
    std::vector<std::uint8_t> bytes;
    std::uint32_t length = 0;
    unsigned requests = 0;
    unsigned reads = 0;
    int control_result = 8;
    bool fail_bulk = false;
    bool overreport = false;
    std::size_t at = 0;

    int send_calibration_read(const std::uint8_t* hdr, unsigned size,
                              unsigned timeout) override
    {
        ++requests;
        require(size == 8 && timeout == 2000 && hdr[0] == 0 &&
                hdr[1] == 0 && hdr[2] == 0 && hdr[3] == 0x10,
                "Incorrect calibration request");
        length = std::uint32_t(hdr[4]) | (std::uint32_t(hdr[5]) << 8) |
                 (std::uint32_t(hdr[6]) << 16) | (std::uint32_t(hdr[7]) << 24);
        return control_result;
    }

    ChunkRead receive_calibration(std::uint8_t* data, std::size_t cap,
                                  unsigned timeout) override
    {
        ++reads;
        require(timeout == 2000 && cap <= 65536, "Unbounded bulk request");
        if (fail_bulk || at == bytes.size()) return {ChunkStatus::FAILED, 0};
        if (overreport) return {ChunkStatus::OK, cap + 1};
        const auto n = std::min({cap, std::size_t(37), bytes.size() - at});
        std::copy(bytes.begin() + at, bytes.begin() + at + n, data);
        at += n;
        return {ChunkStatus::OK, n};
    }
};

std::vector<std::uint8_t> rows(unsigned width, unsigned count, std::uint16_t sample)
{
    std::vector<std::uint8_t> out(width * 3u * count * 2u);
    for (std::size_t i = 0; i < out.size(); i += 2) {
        out[i] = static_cast<std::uint8_t>(sample);
        out[i + 1] = static_cast<std::uint8_t>(sample >> 8);
    }
    return out;
}

void two_stages_reuse_existing_capture()
{
    constexpr unsigned width = 42;
    FakeUsb dark_port;
    dark_port.bytes = rows(width, 32, 1024);
    CalibrationUsbReadSource dark(dark_port, CalibrationReadStage::DARK, width);
    std::vector<std::uint8_t> data;
    require(!read_calibration_samples(dark, data) && dark_port.reads == 0 &&
            dark_port.requests == 0, "Unarmed source read USB");
    require(dark.arm() && dark_port.length == width * 32 * 6 &&
            read_calibration_samples(dark, data) && data == dark_port.bytes,
            "Dark stage capture failed");
    const auto dark_ref = calculate_dark_shading(data, width);
    const auto dark_upload = reconstruct_shading_upload(data, dark_ref, ShadingStage::DARK);
    require(dark_upload.logical_bytes == 512 && dark_upload.bulk_bytes.size() == 512,
            "Dark shading layout differs");
    require(dark.state() == CalibrationUsbState::COMPLETE &&
            dark.remaining_bytes() == 0 && !dark.arm() &&
            !read_calibration_samples(dark, data), "Dark was not terminal");
    FakeUsb bright_port;
    bright_port.bytes = rows(width, 48, 32768);
    CalibrationUsbReadSource bright(bright_port, CalibrationReadStage::BRIGHT, width);
    require(bright.arm() && bright_port.length == width * 48 * 6 &&
            read_calibration_samples(bright, data) && data == bright_port.bytes,
            "Bright stage capture failed");
    const auto bright_ref = calculate_bright_shading(data, dark_ref);
    const auto bright_upload = reconstruct_shading_upload(data, bright_ref, ShadingStage::BRIGHT);
    require(bright.state() == CalibrationUsbState::COMPLETE &&
            bright_ref.ordinary.size() == width * 3 && bright_upload.logical_bytes == 512,
            "Bright result missing");
    const unsigned gains[] = {18432, 18816, 19392};
    for (std::size_t i = 0; i < bright_ref.ordinary.size(); ++i)
        require(bright_ref.ordinary[i].reference == 1024 &&
                bright_ref.ordinary[i].gain == gains[i % 3], "Shading result differs");

    require(dark_port.requests == 1 && bright_port.requests == 1 &&
            dark_port.reads > 1 && bright_port.reads > 1,
            "Unexpected transfer count");
}

void errors_latch_and_do_not_retry()
{
    FakeUsb short_port;
    short_port.control_result = 7;
    CalibrationUsbReadSource short_source(short_port, CalibrationReadStage::DARK, 1452);
    require(!short_source.arm() && !short_source.arm() && short_port.requests == 1 &&
            short_port.reads == 0, "Retried short control OUT");

    FakeUsb bad_bulk;
    bad_bulk.bytes = rows(1, 32, 100);
    bad_bulk.fail_bulk = true;
    CalibrationUsbReadSource failed(bad_bulk, CalibrationReadStage::DARK, 1);
    std::uint8_t buffer[100];
    require(failed.arm() && failed.read(buffer, sizeof(buffer)).status == ChunkStatus::FAILED &&
            failed.state() == CalibrationUsbState::FAILED &&
            failed.read(buffer, sizeof(buffer)).status == ChunkStatus::FAILED &&
            bad_bulk.reads == 1, "Retried failed bulk IN");

    FakeUsb over;
    over.bytes = rows(1, 32, 100);
    over.overreport = true;
    CalibrationUsbReadSource overflow(over, CalibrationReadStage::DARK, 1);
    require(overflow.arm() && overflow.read(buffer, sizeof(buffer)).status == ChunkStatus::FAILED &&
            overflow.state() == CalibrationUsbState::FAILED,
            "Accepted overreported bytes");
}

void bounds_fail_before_usb()
{
    FakeUsb usb;
    bool rejected = false;
    try { CalibrationUsbReadSource no_width(usb, CalibrationReadStage::DARK, 0); }
    catch (const std::invalid_argument&) { rejected = true; }
    require(rejected, "Accepted zero width");
    rejected = false;
    try { CalibrationUsbReadSource too_wide(usb, CalibrationReadStage::BRIGHT, 10201); }
    catch (const std::invalid_argument&) { rejected = true; }
    require(rejected, "Accepted invalid width");
    rejected = false;
    try { CalibrationUsbReadSource too_large(usb, CalibrationReadStage::BRIGHT,
                                                42, 65537); }
    catch (const std::invalid_argument&) { rejected = true; }
    require(rejected && usb.requests == 0 && usb.reads == 0,
            "Invalid bounds reached USB");
}

void exact_frame_failures()
{
    FakeUsb usb;
    usb.bytes = rows(42, 48, 32768);
    usb.bytes.pop_back();
    CalibrationUsbReadSource source(usb, CalibrationReadStage::BRIGHT, 42);
    std::vector<std::uint8_t> data;
    require(source.arm() && !read_calibration_samples(source, data),
            "Incomplete frame accepted");
    const auto reads = usb.reads;
    require(!read_calibration_samples(source, data) && usb.reads == reads,
            "Incomplete frame retried");
}
} // namespace

int main()
{
    try {
        two_stages_reuse_existing_capture();
        errors_latch_and_do_not_retry();
        bounds_fail_before_usb();
        exact_frame_failures();
        std::cout << "OPTICBOOK4800_CALIBRATION_USB_OK\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
