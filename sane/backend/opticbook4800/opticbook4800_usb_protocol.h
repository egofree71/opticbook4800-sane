// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_USB_PROTOCOL_H
#define BACKEND_OPTICBOOK4800_USB_PROTOCOL_H

/** @file @brief GL845 USB wire fields and the standard bounded read policy. */
#include <cstddef>
#include <cstdint>

namespace opticbook4800 {

// Observed (USB; HARDWARE.md, "Genesys register access"): vendor/device control
// transfers. bRequest 0x04 addresses ASIC registers and AHB descriptors;
// bRequest 0x0c addresses the USB core, not the ASIC register space.
constexpr std::uint8_t kVendorOut = 0x40;
constexpr std::uint8_t kVendorIn = 0xc0;
constexpr std::uint8_t kAsicRequest = 0x04;
constexpr std::uint8_t kCoreRequest = 0x0c;
constexpr std::uint16_t kRegisterWriteValue = 0x0083;
constexpr std::uint16_t kRegisterWriteIndex = 0;
constexpr std::uint16_t kReadValue = 0x008e;
constexpr std::uint16_t kAhbTransferValue = 0x0082;
// Register read wIndex = (8-bit ASIC address << 8) | 0x22;
// the returned value is followed by the same marker as core index 0x20.
constexpr std::uint16_t kRegisterReadIndexTag = 0x22;
/** wIndex of the single-register read of @p address. */
constexpr std::uint16_t register_read_index(std::uint8_t address)
{
    return static_cast<std::uint16_t>((static_cast<unsigned>(address) << 8) | kRegisterReadIndexTag);
}
constexpr std::uint8_t kLinkMarker = 0x55;
// USB 2.0, bmRequestType bit 7: device-to-host data stage.
constexpr std::uint8_t kRequestTypeDeviceToHost = 0x80;
/** True for a control request whose data stage is device-to-host (IN). */
constexpr bool is_control_in(std::uint8_t request_type)
{
    return (request_type & kRequestTypeDeviceToHost) != 0;
}
constexpr std::uint16_t kCoreAckIndex = 0x20;
constexpr std::uint16_t kCoreTransferStatusIndex = 0x18;

// Observed (USB): AHB wIndex distinguishes calibration/ordinary reads,
// writes and the main image read; descriptor = LE32 address, LE32 count.
constexpr std::uint16_t kAhbReadIndex = 0;
constexpr std::uint16_t kAhbWriteIndex = 1;
constexpr std::uint16_t kAhbImageReadIndex = 8;
constexpr int kAhbDescriptorBytes = 8;
constexpr std::uint8_t kBulkInEndpoint = 0x81;
constexpr std::uint8_t kBulkOutEndpoint = 0x02;

// Observed (USB, calibration and main-image reads; HARDWARE.md):
// same starting address, distinct wIndex. Motor uploads use their own slots.
constexpr std::uint32_t kScanReadAddress = 0x10000000;
// Observed (USB, shading uploads): dedicated AHB bank at 0x10014000.
constexpr std::uint32_t kShadingAddress = 0x10014000;

// Observed (USB, AHB uploads): core index 0x18 may report 0x0a
// before completion 0x02. The calibration-read guard masks these bits
// instead of requiring exact equality; retain that separate predicate.
constexpr std::uint8_t kAhbBusyStatus = 0x0a;
constexpr std::uint8_t kAhbCompleteStatus = 0x02;
constexpr std::uint8_t kCalibrationCompletionMask = 0x0a;

// Software policy: 64 KiB per bulk-IN request at every supported DPI.
// Windows uses this size at 300 dpi but larger blocks in some other modes
// (DEVELOPMENT.md, scan performance); not a GL845 or USB maximum.
constexpr std::size_t kMaxBulkReadBytes = 65536;
// Software policy: common default and accepted upper bound for the bounded
// scan I/O capabilities, in ms per request, not a hardware deadline.
constexpr unsigned kDefaultScanTimeoutMs = 2000;
constexpr unsigned kMaxScanTimeoutMs = 10000;

// Software policy: cap the ordinary ASIC write batch at 32 address/value
// pairs, matching the largest observed Windows E1 batch (64 data bytes).
constexpr unsigned kMaxRegisterPairs = 32;
constexpr unsigned kMaxRegisterBatchBytes = 2u * kMaxRegisterPairs;
// Software policy: short bounded control requests in the scanner runtime.
constexpr unsigned kControlTimeoutMs = 500;

// Software policy: bounded AHB completion checks (not a hardware minimum).
// The existing writers differ in whether they pause after the last poll.
constexpr unsigned kAhbCompletionPolls = 5;
constexpr unsigned kAhbCompletionPollMs = 2;

} // namespace opticbook4800
#endif
