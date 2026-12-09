// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/**
 * @file
 * @brief Validated shading AHB descriptor, single bulk write and acknowledgement.
 *
 * Failures latch before attempting USB; no retry, scan action or STOP exists.
 */

#include "opticbook4800_exception_report.h"
#include "opticbook4800_usb_protocol.h"
#include "opticbook4800_shading_usb.h"

#include <array>

namespace opticbook4800 {
namespace {
// Observed (USB, 1200 dpi): 124336 logical bytes, padded to 124416.
// Software policy: other supported widths fit within 64 KiB. These are
// bulk-OUT shading bounds, not the independent bulk-IN block limit.
constexpr unsigned kMaxFull1200ShadingUploadBytes = 124416;
constexpr unsigned kMaxOtherShadingUploadBytes = 65536;
}

bool ShadingUsbWriter::upload(const ShadingUpload& table,
                             std::uint32_t width_pixels, bool partial_window)
{
    if (state_ != ShadingWriteState::NEW) return false;
    state_ = ShadingWriteState::FAILED;

    // Software policy: full calibration widths must be observed in
    // Windows 300-dpi traces, the full-platen 150-dpi (1276) and 600-dpi
    // (5100) widths, the 100-dpi tables (850, observed at DPISET 400)
    // and the 1200-dpi tables (10200),
    // not the generic offline arithmetic range. For a partial main window,
    // the enclosing port enforces the exact width and stage of its plan.
    if (partial_window ? (!width_pixels || width_pixels > kCalibrationMaxWidthPixels)
                       : !supported_shading_width(width_pixels)) return false;

    const std::size_t lanes = static_cast<std::size_t>(width_pixels) * 3;
    const std::size_t expected = kShadingRecordBytes *
        (lanes + kShadingExtraPerBlock * (lanes / kShadingOrdinaryPerBlock));
    const std::size_t padded = (expected + kShadingAlignmentBytes - 1) /
        kShadingAlignmentBytes * kShadingAlignmentBytes;

    if (timeout_ms_ == 0 || timeout_ms_ > kMaxScanTimeoutMs ||
        table.logical_bytes != expected || table.bulk_bytes.size() != padded ||
        // Observed 1200-dpi full-platen shading: 124336 logical bytes,
        // 124416 bytes in one padded USB upload (fits the reserved SDRAM
        // 0x10014000..0x10033fff interval).
        padded > (width_pixels > 5100 ?
                  kMaxFull1200ShadingUploadBytes : kMaxOtherShadingUploadBytes)) return false;

    // A truncated or nonzero-padded host buffer must never reach USB.
    for (std::size_t index = expected; index < padded; ++index) {
        if (table.bulk_bytes[index] != 0) return false;
    }

    constexpr std::uint32_t address = kShadingAddress;
    const std::uint32_t count = table.logical_bytes;
    const std::array<std::uint8_t, kAhbDescriptorBytes> header{{
        static_cast<std::uint8_t>(address),
        static_cast<std::uint8_t>(address >> 8),
        static_cast<std::uint8_t>(address >> 16),
        static_cast<std::uint8_t>(address >> 24),
        static_cast<std::uint8_t>(count),
        static_cast<std::uint8_t>(count >> 8),
        static_cast<std::uint8_t>(count >> 16),
        static_cast<std::uint8_t>(count >> 24)
    }};

    try {
        if (port_.send_shading_header(header.data(), kAhbDescriptorBytes, timeout_ms_) != kAhbDescriptorBytes)
            return false;
        if (port_.send_shading_bulk(table.bulk_bytes.data(), padded, timeout_ms_) !=
            static_cast<int>(padded)) return false;

        // Software policy (motor uploader): bounded read-only polls, never a
        // second AHB header or retransmission following an ambiguous result.
        for (unsigned poll = 0; poll < kAhbCompletionPolls; ++poll) {
            std::uint8_t status = 0;
            if (!port_.read_upload_status(status)) return false;
            if (status == kAhbCompleteStatus) {
                state_ = ShadingWriteState::COMPLETE;
                return true;
            }

            if (status != kAhbBusyStatus) return false;
            if (poll + 1 < kAhbCompletionPolls) port_.pause_ms(kAhbCompletionPollMs);
        }
    } catch (...) {
        diagnostics::note_unless_refusal("usb", OPTICBOOK4800_SITE);
        return false;
    }

    return false;
}

} // namespace opticbook4800
