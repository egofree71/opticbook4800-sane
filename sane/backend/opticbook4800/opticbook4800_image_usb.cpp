// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/**
 * @file
 * @brief Fail-closed AHB request and bulk-IN bridge, independent of USB API.
 */

#include "opticbook4800_exception_report.h"
#include "opticbook4800_usb_protocol.h"
#include "opticbook4800_image_usb.h"

namespace opticbook4800 {

bool MainImageUsbBridge::arm(MainImageBulkSource& source,
                             const MainImageReadReference& reference)
{
    if (request_attempted_) return false;
    request_attempted_ = true;

    const auto descriptor = reference.descriptor_bytes();

    // Observed (USB, 300-dpi main image): fixed control-OUT 40/04/0082/0008
    // contains LE address 0x10000000 and the exact declared image byte count.
    // Exact count and memory layout are checked by the constructed source;
    // the port independently requires the same plan's descriptor.
    const bool recognized = reference.usb_value == kAhbTransferValue &&
                            reference.usb_index == kAhbImageReadIndex &&
                            reference.ahb_address == kScanReadAddress &&
                            reference.bulk_in_endpoint == kBulkInEndpoint;
    const MainImageReadCompletion proposed = {
        kVendorOut, kAsicRequest, reference.usb_value, reference.usb_index, descriptor, true
    };

    // The source must agree BEFORE a device can receive the AHB command.
    // Transport completion is still checked separately after the write.
    if (!recognized || !source.accepts_image_request(proposed)) {
        source.confirm_image_request({kVendorOut, kAsicRequest, reference.usb_value,
                                      reference.usb_index, descriptor, false});
        return false;
    }

    int transferred = -1;
    try {
        transferred = port_.send_image_read(descriptor.data(),
                                            static_cast<unsigned>(descriptor.size()),
                                            kDefaultScanTimeoutMs);
    } catch (...) {
        diagnostics::note_unless_refusal("usb", OPTICBOOK4800_SITE);
        transferred = -1;
    }

    const MainImageReadCompletion completion = {
        kVendorOut, kAsicRequest, reference.usb_value, reference.usb_index, descriptor,
        transferred == static_cast<int>(descriptor.size())
    };
    request_accepted_ = source.confirm_image_request(completion);
    return request_accepted_;
}

ChunkRead MainImageUsbBridge::read_bulk(std::uint8_t endpoint, std::uint8_t* out,
                                        std::size_t capacity, unsigned timeout_ms)
{
    if (!request_accepted_ || endpoint != kBulkInEndpoint || out == nullptr || capacity == 0 ||
        capacity > kMaxBulkReadBytes || timeout_ms == 0 || timeout_ms > kMaxScanTimeoutMs)
        return {ChunkStatus::FAILED, 0};
    try {
        const auto result = port_.receive_image(out, capacity, timeout_ms);
        if (result.status != ChunkStatus::OK || result.bytes == 0 ||
            result.bytes > capacity) {
            request_accepted_ = false;
            return {ChunkStatus::FAILED, 0};
        }

        return result;
    } catch (...) {
        diagnostics::note_unless_refusal("usb", OPTICBOOK4800_SITE);
        request_accepted_ = false;
        return {ChunkStatus::FAILED, 0};
    }
}

} // namespace opticbook4800
