// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/**
 * @file
 * @brief USB framing and exact byte budget for profile calibration reads.
 *
 * Offline-testable: the injected capability controls all external USB I/O.
 */

#include "opticbook4800_exception_report.h"
#include "opticbook4800_usb_protocol.h"
#include "opticbook4800_calibration_usb.h"
#include "opticbook4800_scan_session_reference.h"

#include <algorithm>
#include <stdexcept>

namespace opticbook4800 {
namespace {

bool stage_width_supported(CalibrationReadStage stage, std::uint32_t width)
{
    switch (stage) {
    case CalibrationReadStage::PRELIMINARY_ONE_LINE:
        return width == kPreliminaryNarrowPixels || width == kPreliminaryWidePixelsSpeed4 ||
               width == kPreliminaryWidePixelsSpeed2 || width == kPreliminaryWidePixelsSpeed1;
    case CalibrationReadStage::DARK:
    case CalibrationReadStage::BRIGHT:
        // The observed wide preliminary line (10388) exceeds the shading
        // width limit; dark/bright frames stay within it.
        return width <= kCalibrationMaxWidthPixels;
    default:
        return false;
    }
}

/** RGB16 rows of one calibration read. */
std::uint32_t stage_rows(CalibrationReadStage stage) noexcept
{
    switch (stage) {
        case CalibrationReadStage::PRELIMINARY_ONE_LINE: return 1;
        case CalibrationReadStage::DARK: return kDarkRows;
        case CalibrationReadStage::BRIGHT: break;
    }

    return kBrightRows;
}

} // namespace

CalibrationUsbReadSource::CalibrationUsbReadSource(
    CalibrationUsbPort& port, CalibrationReadStage stage,
    std::uint32_t width_pixels, std::size_t max_transfer_bytes, unsigned timeout_ms)
    : port_(port),
      expected_bytes_(width_pixels * kCalibrationBytesPerPixel * stage_rows(stage)),
      remaining_bytes_(expected_bytes_),
      max_transfer_bytes_(max_transfer_bytes), timeout_ms_(timeout_ms)
{
    if (!stage_width_supported(stage, width_pixels) ||
        width_pixels == 0 ||
        max_transfer_bytes == 0 || max_transfer_bytes > kMaxBulkReadBytes ||
        timeout_ms == 0 || timeout_ms > kMaxScanTimeoutMs)
        throw std::invalid_argument("Unsupported calibration transfer parameters");
}

bool CalibrationUsbReadSource::arm()
{
    if (state_ != CalibrationUsbState::UNARMED) return false;

    // Observed (USB, 300 dpi; docs/HARDWARE.md): wIndex=0 (unlike the
    // main image's wIndex=8), AHB address 0x10000000 and LE byte count.
    const std::array<std::uint8_t, kAhbDescriptorBytes> descriptor{{
        static_cast<std::uint8_t>(kScanReadAddress),
        static_cast<std::uint8_t>(kScanReadAddress >> 8),
        static_cast<std::uint8_t>(kScanReadAddress >> 16),
        static_cast<std::uint8_t>(kScanReadAddress >> 24),
        static_cast<std::uint8_t>(expected_bytes_),
        static_cast<std::uint8_t>(expected_bytes_ >> 8),
        static_cast<std::uint8_t>(expected_bytes_ >> 16),
        static_cast<std::uint8_t>(expected_bytes_ >> 24)
    }};
    state_ = CalibrationUsbState::FAILED; // Latch before an uncertain OUT.
    int transferred = -1;
    try {
        transferred = port_.send_calibration_read(descriptor.data(), kAhbDescriptorBytes, timeout_ms_);
    } catch (...) {
        diagnostics::note_unless_refusal("usb", OPTICBOOK4800_SITE);
        return false;
    }

    if (transferred != kAhbDescriptorBytes) return false;
    state_ = CalibrationUsbState::READING;
    return true;
}

ChunkRead CalibrationUsbReadSource::read(std::uint8_t* out, std::size_t capacity)
{
    if (state_ != CalibrationUsbState::READING)
        return {ChunkStatus::FAILED, 0};
    if (!out || capacity == 0 || remaining_bytes_ == 0) {
        state_ = CalibrationUsbState::FAILED;
        return {ChunkStatus::FAILED, 0};
    }

    const std::size_t count = std::min(
        {capacity, max_transfer_bytes_, static_cast<std::size_t>(remaining_bytes_)});
    ChunkRead result{ChunkStatus::FAILED, 0};
    try {
        result = port_.receive_calibration(out, count, timeout_ms_);
    } catch (...) {
        diagnostics::note_unless_refusal("usb", OPTICBOOK4800_SITE);
        state_ = CalibrationUsbState::FAILED;
        return {ChunkStatus::FAILED, 0};
    }

    if (result.status != ChunkStatus::OK || result.bytes == 0 || result.bytes > count) {
        state_ = CalibrationUsbState::FAILED;
        return {ChunkStatus::FAILED, 0};
    }

    remaining_bytes_ -= static_cast<std::uint32_t>(result.bytes);
    if (remaining_bytes_ == 0) state_ = CalibrationUsbState::COMPLETE;
    return result;
}

bool read_calibration_samples(CalibrationUsbReadSource& source,
                              std::vector<std::uint8_t>& data)
{
    if (source.state() != CalibrationUsbState::READING ||
        source.remaining_bytes() != source.expected_bytes()) return false;
    const std::size_t bytes = source.expected_bytes();
    data.resize(bytes);
    FrameAcquisition frame(source, bytes);
    for (std::size_t offset = 0; offset < bytes;) {
        const auto count = std::min<std::size_t>(kMaxBulkReadBytes, bytes - offset);
        if (!frame.read_exact(count, data.data() + offset)) return false;
        offset += count;
    }

    return frame.state() == AcquisitionState::COMPLETE &&
           source.state() == CalibrationUsbState::COMPLETE;
}

} // namespace opticbook4800
