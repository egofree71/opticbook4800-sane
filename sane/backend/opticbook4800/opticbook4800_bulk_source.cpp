// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/**
 * @file
 * @brief Fail-closed, exact-frame main-image bulk stream without device I/O.
 *
 * The caller supplies a transport whose read_bulk() is responsible for the
 * physical USB interaction. This unit never initiates acquisition or motion.
 */

#include "opticbook4800_registers.h"
#include "opticbook4800_usb_protocol.h"
#include "opticbook4800_bulk_source.h"

#include <algorithm>
#include <stdexcept>

namespace opticbook4800 {

MainImageBulkSource::MainImageBulkSource(BulkInTransport& transport,
                                       const MainImageReadReference& reference,
                                       std::size_t max_transfer_bytes,
                                       unsigned timeout_ms)
    : transport_(transport), reference_(reference),
      max_transfer_bytes_(max_transfer_bytes), timeout_ms_(timeout_ms),
      remaining_bytes_(reference.declared_bytes)
{
    // Observed (USB, 300 dpi RGB/gray/B&W): the main image is read at
    // AHB 0x10000000 after a 0x0082/0x0008 request, on bulk IN 0x81.
    // Validate the exact plan rather than a second list of frame sizes.
    // This also refuses fabricated or internally inconsistent references.
    const auto plan = reference_.rectangle.valid() ?
        make_scan_plan(reference_.area, reference_.mode, reference_.requested, reference_.rectangle) :
        make_scan_plan(reference_.area, reference_.mode, reference_.requested);

    MainStartSnapshot expected;
    for (const auto& b : plan.mode_bytes) expected.add(b.address, b.value);
    const auto maxwd = (static_cast<unsigned>(expected.value(gl845::REG_MAXWD)) << 16) |
                       (static_cast<unsigned>(expected.value(gl845::REG_MAXWD_MID)) << 8) | expected.value(gl845::REG_MAXWD_LOW);

    if (reference_.declared_bytes != plan.frame.declared_bytes ||
        reference_.reg20_bufsel != expected.value(gl845::REG_BUFSEL) ||
        reference_.reg35_37_maxwd != maxwd || reference_.regf8_bank != expected.value(gl845::REG_0xF8))
        throw std::invalid_argument("Main-image/SDRAM layout differs from plan");

    if (reference_.usb_value != kAhbTransferValue || reference_.usb_index != kAhbImageReadIndex ||
        reference_.ahb_address != kScanReadAddress ||
        reference_.bulk_in_endpoint != kBulkInEndpoint || reference_.declared_bytes == 0 ||
        max_transfer_bytes_ == 0 || max_transfer_bytes_ > kMaxBulkReadBytes ||
        timeout_ms_ == 0 || timeout_ms_ > kMaxScanTimeoutMs)
        throw std::invalid_argument("Unsupported main-image bulk parameters");
}

bool MainImageBulkSource::accepts_image_request(
    const MainImageReadCompletion& completion) const noexcept
{
    return state_ == BulkStreamState::UNARMED &&
           completion.successful && completion.request_type == kVendorOut &&
           completion.request == kAsicRequest && completion.value == reference_.usb_value &&
           completion.index == reference_.usb_index &&
           completion.data == reference_.descriptor_bytes();
}

bool MainImageBulkSource::confirm_image_request(
    const MainImageReadCompletion& completion) noexcept
{
    if (state_ != BulkStreamState::UNARMED)
        return false;
    if (!accepts_image_request(completion)) {
        state_ = BulkStreamState::FAILED;
        return false;
    }

    state_ = BulkStreamState::READING;
    return true;
}

ChunkRead MainImageBulkSource::read(std::uint8_t* out, std::size_t capacity)
{
    if (state_ != BulkStreamState::READING)
        return {ChunkStatus::FAILED, 0};
    if (out == nullptr || capacity == 0 || remaining_bytes_ == 0) {
        state_ = BulkStreamState::FAILED;
        return {ChunkStatus::FAILED, 0};
    }

    const std::size_t requested = std::min(
        {capacity, max_transfer_bytes_, static_cast<std::size_t>(remaining_bytes_)});
    ChunkRead result;
    try {
        result = transport_.read_bulk(reference_.bulk_in_endpoint, out,
                                      requested, timeout_ms_);
    } catch (...) {
        state_ = BulkStreamState::FAILED;
        throw;
    }

    if (result.status != ChunkStatus::OK || result.bytes == 0 ||
        result.bytes > requested) {
        state_ = BulkStreamState::FAILED;
        return {ChunkStatus::FAILED, 0};
    }

    remaining_bytes_ -= static_cast<std::uint32_t>(result.bytes);
    if (remaining_bytes_ == 0)
        state_ = BulkStreamState::COMPLETE;
    return result;
}

} // namespace opticbook4800
