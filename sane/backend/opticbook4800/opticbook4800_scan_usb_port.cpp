// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/**
 * @file
 * @brief GL845 USB framing, register observation and exact transfer budgets.
 *
 * Stage control is implemented in opticbook4800_scan_control.cpp. Both files use the same port state.
 * Waits are bounded read-only polls; an expired wait poisons the port and
 * is never treated as a stopped motor. This module opens no device.
 */

#include "opticbook4800_registers.h"
#include "opticbook4800_usb_protocol.h"
#include "opticbook4800_scan_usb_port.h"
#include "opticbook4800_motor_tables.h"
#include "opticbook4800_scan_observer.h"
#include "opticbook4800_scan_session_reference.h"
#include "opticbook4800_e1_profile.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <initializer_list>
#include <stdexcept>

namespace opticbook4800 {
namespace {

// Calibration transport is always RGB16 (6 bytes/pixel), and shading
// uses the main window's width, not the SANE presentation rectangle.
std::uint32_t calibration_bytes(ScanProfile area, unsigned stage)
{
    if (stage >= kCalibrationStageCount) return 0;
    if (stage < kPreliminaryLineCount)
        return preliminary_width(area, stage) * kCalibrationBytesPerPixel;

    const auto width = full_platen(area) ? profile_rgb_frame(area).width_pixels :
                                           kMainStart300RgbFrame.width_pixels;
    const auto rows = stage == kDarkStageIndex ? kDarkRows : kBrightRows;
    return width * kCalibrationBytesPerPixel * rows;
}

// Software policy: bounded read-only waits. Observed Windows durations
// (same capture): feeds 0.40 s and 0.64 s; data ready 11..100 ms after
// REG0F; motion flags clear within one poll of a scan-enable clear.
constexpr unsigned kDataPollMs = 5;
constexpr unsigned kCalibrationDataPolls = 400;  // ~2 s
constexpr unsigned kImageDataPolls = 600;        // ~3 s
constexpr unsigned kIdlePolls = 400;             // ~2 s
std::uint32_t decode_le32(const std::uint8_t* b)
{
    return std::uint32_t(b[0]) | (std::uint32_t(b[1]) << 8) |
           (std::uint32_t(b[2]) << 16) | (std::uint32_t(b[3]) << 24);
}

bool ahb_descriptor(const std::uint8_t* bytes, unsigned size,
                    std::uint32_t address, std::uint32_t length)
{
    return bytes && size == kAhbDescriptorBytes && decode_le32(bytes) == address &&
           decode_le32(bytes + 4) == length;
}

} // namespace

const char* BoundedScanUsbPort::failure_reason() const noexcept
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    return failure_reason_;
}

int BoundedScanUsbPort::failure_actual() const noexcept
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    return failure_actual_;
}

int BoundedScanUsbPort::failure_register() const noexcept
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    return failure_register_;
}

unsigned BoundedScanUsbPort::failure_register_read() const noexcept
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    return failure_register_read_;
}

std::array<ScanRegisterReadSample, BoundedScanUsbPort::kRecentRegisterReads>
BoundedScanUsbPort::recent_register_reads() const noexcept
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    std::array<ScanRegisterReadSample, kRecentRegisterReads> ordered{};

    // Read n lives in slot n % size: the oldest kept one follows the newest.
    const std::size_t next = (register_reads_ + 1) % kRecentRegisterReads;
    for (std::size_t i = 0; i < kRecentRegisterReads; ++i)
        ordered[i] = recent_reads_[(next + i) % kRecentRegisterReads];
    return ordered;
}

ScanStatusRefusal BoundedScanUsbPort::status_refusal() const noexcept
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    return status_refusal_;
}

int BoundedScanUsbPort::failure_expected() const noexcept
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    return failure_expected_;
}

ScanDataReadySample BoundedScanUsbPort::last_data_ready_sample() const noexcept
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    return last_data_ready_sample_;
}

bool BoundedScanUsbPort::failed() const noexcept
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    return failed_;
}

bool BoundedScanUsbPort::read_unlocked(std::uint8_t address,
                                             std::uint8_t& value)
{
    if (failed_) return false;
    try {
        std::uint8_t bytes[2]{};
        const unsigned ordinal = ++register_reads_;

        // Observed (USB; docs/HARDWARE.md): C0/04/008E, index=(REG<<8)|22.
        const int count = usb_.control_in(kVendorIn, kAsicRequest, kReadValue,
                                          register_read_index(address), bytes, 2,
                                          kControlTimeoutMs);
        // Diagnostics only: memory, no request.
        auto& sample = recent_reads_[ordinal % kRecentRegisterReads];
        sample.ordinal = ordinal;
        sample.address = address;
        sample.ok = count == 2 && bytes[1] == kLinkMarker;
        sample.value = sample.ok ? bytes[0] : 0;
        if (!sample.ok) {
            failure_register_ = address;
            failure_register_read_ = ordinal;
        }

        if (count != 2) return deny_unlocked("register read USB count/error", count, 2);
        if (bytes[1] != kLinkMarker)
            return deny_unlocked("register read marker invalid", bytes[1], kLinkMarker);
        value = bytes[0];
        return true;
    } catch (...) { return deny_exception_unlocked(OPTICBOOK4800_SITE); }
}

bool BoundedScanUsbPort::read_register(std::uint8_t address,
                                              std::uint8_t& value)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    value = 0;
    return read_unlocked(address, value);
}

bool BoundedScanUsbPort::read_motor_status(MotorAuditStatus& status)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    status = {};
    if (failed_) return false;
    try {
        ScanRegisterObserver observer(*this);
        if (!observer.read_motor_audit_status(status)) {
            // Same refusal as before. Diagnostics only: when every read was
            // answered, name the status check instead of the generic reason.
            if (!failed_ && observer.status_refusal()) {
                status_refusal_.reason = observer.status_refusal();
                status_refusal_.address = observer.status_refusal_register();
                status_refusal_.first = observer.status_refusal_first();
                status_refusal_.second = observer.status_refusal_second();
                return deny_unlocked(observer.status_refusal());
            }

            return deny_unlocked();
        }

        return true;
    } catch (...) { return deny_exception_unlocked(OPTICBOOK4800_SITE); }
}

int BoundedScanUsbPort::write_pairs_unlocked(
    const std::uint8_t* pairs, unsigned length, unsigned timeout_ms)
{
    // An unsupported image mode refuses before the first write, even a
    // timing or sensor batch (see the constructor).
    if (failed_ || !image_mode_supported() || !pairs || !length || length > kMaxRegisterBatchBytes ||
        (length & 1) || !timeout_valid(timeout_ms)) {
        deny_unlocked(image_mode_supported() ? "guard or USB operation refused"
                                             : "unsupported image mode/area");
        return -1;
    }

    try {
        // Observed (USB; docs/HARDWARE.md): 40/04/0083/0000 ASIC pairs.
        const int result = usb_.control_out(kVendorOut, kAsicRequest, kRegisterWriteValue, kRegisterWriteIndex,
                                             pairs, length, timeout_ms);
        if (result != static_cast<int>(length)) {
            deny_unlocked("register write USB count/error", result, static_cast<int>(length));
            return -1;
        }

        // Observed (USB, Windows and Linux):
        // each register write is followed by USB-core index 0x20 = 0x55.
        std::uint8_t ack = 0;
        const int count = usb_.control_in(kVendorIn, kCoreRequest, kReadValue, kCoreAckIndex,
                                          &ack, 1, kControlTimeoutMs);
        if (count != 1) {
            deny_unlocked("register write ack USB count/error", count, 1);
            return -1;
        }

        if (ack != kLinkMarker) {
            deny_unlocked("register write ack marker invalid", ack, kLinkMarker);
            return -1;
        }

        return result;
    } catch (...) {
        deny_exception_unlocked(OPTICBOOK4800_SITE);
        return -1;
    }
}

bool BoundedScanUsbPort::read_header_ack_unlocked()
{
    // Observed (USB, Windows): USB-core index 0x20 returns 0x55 between
    // an AHB read header and bulk IN. This framing is exercised on Linux;
    // the validated table-upload sequence omits this read.
    std::uint8_t ack = 0;
    const int count = usb_.control_in(kVendorIn, kCoreRequest, kReadValue, kCoreAckIndex,
                                      &ack, 1, kControlTimeoutMs);
    if (count != 1)
        return deny_unlocked("AHB header ack USB count/error", count, 1);
    if (ack != kLinkMarker)
        return deny_unlocked("AHB header ack marker invalid", ack, kLinkMarker);
    return true;
}

bool BoundedScanUsbPort::write_batch_unlocked(const StagePair* pairs,
                                                    std::size_t count)
{
    if (failed_ || !pairs || count == 0 || count > kMaxRegisterPairs) return deny_unlocked();
    std::array<std::uint8_t, kMaxRegisterBatchBytes> bytes{};
    for (std::size_t i = 0; i < count; ++i) {
        // No table may carry the action or reset commands.
        if (pairs[i].address == gl845::REG_0x0E || pairs[i].address == gl845::REG_0x0F)
            return deny_unlocked();
        bytes[2 * i] = pairs[i].address;
        bytes[2 * i + 1] = pairs[i].value;
    }

    const auto length = static_cast<unsigned>(2 * count);
    return write_pairs_unlocked(bytes.data(), length, kControlTimeoutMs) ==
           static_cast<int>(length);
}

bool BoundedScanUsbPort::write_one_unlocked(std::uint8_t address,
                                                  std::uint8_t value)
{
    const std::uint8_t pair[2] = {address, value};
    if (failed_ || address == gl845::REG_0x0E) return deny_unlocked();
    return write_pairs_unlocked(pair, 2, kControlTimeoutMs) == 2;
}

bool BoundedScanUsbPort::upload_unlocked(
    std::uint32_t address, std::uint32_t logical_bytes,
    const std::vector<std::uint8_t>& bulk)
{
    if (failed_ || bulk.empty() || bulk.size() > kMotorTableBytes || bulk.size() % 512 ||
        logical_bytes == 0 || logical_bytes > bulk.size())
        return deny_unlocked();

    const std::uint8_t header[kAhbDescriptorBytes] = {
        static_cast<std::uint8_t>(address), static_cast<std::uint8_t>(address >> 8),
        static_cast<std::uint8_t>(address >> 16), static_cast<std::uint8_t>(address >> 24),
        static_cast<std::uint8_t>(logical_bytes),
        static_cast<std::uint8_t>(logical_bytes >> 8), 0, 0
    };

    try {
        // Observed (USB): 40/04/0082/0001 AHB write header, bulk OUT 0x02,
        // then USB-core index 0x18: 0x0A may precede the final 0x02. The
        // table itself is sent exactly once; only the status is re-read.
        if (usb_.control_out(kVendorOut, kAsicRequest, kAhbTransferValue, kAhbWriteIndex,
                             header, kAhbDescriptorBytes, kControlTimeoutMs) != kAhbDescriptorBytes ||
            usb_.bulk_out(kBulkOutEndpoint, bulk.data(), bulk.size(), kDefaultScanTimeoutMs) !=
                static_cast<int>(bulk.size()))
            return deny_unlocked();

        for (unsigned poll = 0; poll < kAhbCompletionPolls; ++poll) {
            std::uint8_t status = 0;
            if (usb_.control_in(kVendorIn, kCoreRequest, kReadValue, kCoreTransferStatusIndex,
                                &status, 1, kControlTimeoutMs) != 1)
                return deny_unlocked();
            if (status == kAhbCompleteStatus) return true;
            if (status != kAhbBusyStatus) return deny_unlocked();
            usb_.pause_ms(kAhbCompletionPollMs);
        }
    } catch (...) { return deny_exception_unlocked(OPTICBOOK4800_SITE); }
    return deny_unlocked();
}

bool BoundedScanUsbPort::await_scan_data_unlocked(unsigned max_polls)
{
    // Observed (USB): after each scan start Windows polls REG41 until
    // BUFEMPTY clears, reads VALIDWORD once, then requests the data. Only
    // REG41 is polled, so its two bits are tested directly.
    // Preserve that already-read status for diagnosis; never poll after a
    // failed bulk transfer or change the USB request sequence.
    last_data_ready_sample_ = {};

    try {
        for (unsigned poll = 0; poll < max_polls; ++poll) {
            std::uint8_t r41 = 0;
            if (!read_unlocked(gl845::REG_0x41, r41)) return false;

            if ((r41 & gl845::REG_0x41_PWRBIT) == 0) return deny_unlocked("data-ready: ASIC PWRBIT absent");

            if ((r41 & gl845::REG_0x41_BUFEMPTY) == 0) {
                std::uint32_t words = 0;
                for (std::uint8_t address = gl845::REG_VALIDWORD; address <= gl845::REG_VALIDWORD_LAST; ++address) {
                    std::uint8_t value = 0;
                    if (!read_unlocked(address, value)) return false;
                    words = (words << 8) | value;
                }

                last_data_ready_sample_.observed = true;
                last_data_ready_sample_.reg41 = r41;
                last_data_ready_sample_.valid_words = words;
                return words != 0 || deny_unlocked("data-ready: VALIDWORD is zero", 0, 1);
            }

            usb_.pause_ms(kDataPollMs);
        }
    } catch (...) { return deny_exception_unlocked(OPTICBOOK4800_SITE); }
    return deny_unlocked("data-ready: BUFEMPTY timeout");
}

bool BoundedScanUsbPort::await_scan_idle_unlocked()
{
    // Observed (USB): after a calibration scan-enable clear REG40 reads
    // 0x73 once, then 0x70 with REG41.MOTORENB clear. REG41 is read only
    // once REG40 reports no activity; a ControllerStatus would need both
    // reads on every poll and change the USB sequence.
    try {
        for (unsigned poll = 0; poll < kIdlePolls; ++poll) {
            std::uint8_t r40 = 0, r41 = 0;
            if (!read_unlocked(gl845::REG_0x40, r40)) return false;
            if ((r40 & gl845::kReg40ActivityBits) == 0) {
                if (!read_unlocked(gl845::REG_0x41, r41)) return false;
                if ((r41 & gl845::REG_0x41_MOTORENB) == 0) return true;
            }

            usb_.pause_ms(kDataPollMs);
        }
    } catch (...) { return deny_exception_unlocked(OPTICBOOK4800_SITE); }
    return deny_unlocked();
}

bool BoundedScanUsbPort::read_reg01(std::uint8_t& value)
{ return read_register(gl845::REG_0x01, value); }

int BoundedScanUsbPort::send_calibration_read(const std::uint8_t* bytes,
                                                     unsigned size, unsigned timeout_ms)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (failed_ || calibration_control_ != CalibrationControl::STARTED ||
        calibration_reads_ >= kCalibrationStageCount || calibration_remaining_ != 0 ||
        !sensor_written_ || afe_words_ < kInitialAfeWordCount) {
        deny_unlocked("calibration AHB request preconditions invalid");
        return -1;
    }

    // Only the bright reference may follow the first (dark) shading upload.
    const unsigned expected_uploads = calibration_reads_ == kBrightStageIndex ? 1 : 0;
    if (shading_uploads_ != expected_uploads || !timeout_valid(timeout_ms) ||
        !ahb_descriptor(bytes, size, kScanReadAddress,
                        calibration_bytes(area_, calibration_reads_))) {
        deny_unlocked("calibration AHB request preconditions invalid");
        return -1;
    }

    calibration_control_ = CalibrationControl::NONE;
    if (!await_scan_data_unlocked(kCalibrationDataPolls)) return -1;
    ++calibration_reads_;
    try {
        const int result = usb_.control_out(kVendorOut, kAsicRequest, kAhbTransferValue, kAhbReadIndex,
                                             bytes, kAhbDescriptorBytes, timeout_ms);
        if (result != kAhbDescriptorBytes) {
            deny_unlocked("calibration AHB header USB count/error", result, kAhbDescriptorBytes);
            return -1;
        }

        if (!read_header_ack_unlocked()) return -1;
        calibration_remaining_ = calibration_bytes(area_, calibration_reads_ - 1);
        return kAhbDescriptorBytes;
    } catch (...) {
        deny_exception_unlocked(OPTICBOOK4800_SITE);
        return -1;
    }
}

ChunkRead BoundedScanUsbPort::receive_calibration(
    std::uint8_t* out, std::size_t capacity, unsigned timeout_ms)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (failed_ || !out || !capacity || capacity > kMaxBulkReadBytes ||
        capacity > calibration_remaining_ || !timeout_valid(timeout_ms)) {
        deny_unlocked();
        return {ChunkStatus::FAILED, 0};
    }

    try {
        const int bytes = usb_.bulk_in(kBulkInEndpoint, out, capacity, timeout_ms);

        // Software policy, every profile: a positive short count is kept and
        // the reader requests the remainder; the exact stage total is still
        // required before the completion status. Errors and zero counts fail.
        if (bytes <= 0 || static_cast<std::size_t>(bytes) > capacity) {
            deny_unlocked("calibration bulk-IN USB count/error", bytes, 1);
            return {ChunkStatus::FAILED, 0};
        }

        calibration_remaining_ -= static_cast<std::uint32_t>(bytes);
        if (calibration_remaining_ == 0) {
            // Observed (USB): USB-core index 0x18 reads 0x02 after each
            // completed calibration read, before the scan-enable clear.
            bool complete = false;
            for (unsigned poll = 0; poll < kAhbCompletionPolls && !complete; ++poll) {
                std::uint8_t status = 0;
                if (usb_.control_in(kVendorIn, kCoreRequest, kReadValue, kCoreTransferStatusIndex,
                                    &status, 1, kControlTimeoutMs) != 1) {
                    deny_unlocked("calibration bulk completion USB read failed");
                    return {ChunkStatus::FAILED, 0};
                }

                complete = (status & kCalibrationCompletionMask) == kAhbCompleteStatus;
                if (!complete) usb_.pause_ms(kAhbCompletionPollMs);
            }

            if (!complete) {
                deny_unlocked("calibration bulk completion status timeout");
                return {ChunkStatus::FAILED, 0};
            }

            calibration_control_ = CalibrationControl::CLEAR_PENDING;
        }

        return {ChunkStatus::OK, static_cast<std::size_t>(bytes)};
    } catch (...) {
        deny_exception_unlocked(OPTICBOOK4800_SITE);
        return {ChunkStatus::FAILED, 0};
    }
}

int BoundedScanUsbPort::send_shading_header(const std::uint8_t* bytes,
                                                   unsigned size, unsigned timeout_ms)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    const bool fresh = (stage_ == Stage::DARK || stage_ == Stage::BRIGHT) &&
                       calibration_reads_ == shading_uploads_ + kBrightStageIndex;
    const bool cached = stage_ == Stage::CACHED_SHADING && afe_words_ == kCachedAfeWordCount &&
                        calibration_reads_ == 0 && shading_uploads_ == 0;
    if (failed_ || calibration_control_ == CalibrationControl::CLEAR_PENDING ||
        (!fresh && !cached) || shading_uploads_ >= 2 ||
        shading_transfer_ != ShadingTransfer::NONE || calibration_remaining_ != 0) {
        deny_unlocked();
        return -1;
    }

    if (!timeout_valid(timeout_ms) ||
        !ahb_descriptor(bytes, size, kShadingAddress, shading_logical_bytes())) {
        deny_unlocked();
        return -1;
    }

    // A failed header is uncertain, and may never be resent.
    shading_transfer_ = ShadingTransfer::HEADER_PENDING;
    shading_status_polls_ = 0;
    try {
        const int result = usb_.control_out(kVendorOut, kAsicRequest, kAhbTransferValue, kAhbWriteIndex,
                                             bytes, kAhbDescriptorBytes, timeout_ms);
        if (result != kAhbDescriptorBytes) {
            deny_unlocked();
            return -1;
        }

        return kAhbDescriptorBytes;
    } catch (...) {
        deny_exception_unlocked(OPTICBOOK4800_SITE);
        return -1;
    }
}

int BoundedScanUsbPort::send_shading_bulk(const std::uint8_t* bytes,
                                                 std::size_t size, unsigned timeout_ms)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (failed_ || shading_transfer_ != ShadingTransfer::HEADER_PENDING || !bytes ||
        size != shading_bulk_bytes() || !timeout_valid(timeout_ms)) {
        deny_unlocked();
        return -1;
    }

    // Software policy: the padded tail is not part of the logical 1342px table.
    for (std::size_t i = shading_logical_bytes(); i < size; ++i) {
        if (bytes[i] != 0) {
            deny_unlocked();
            return -1;
        }
    }

    shading_transfer_ = ShadingTransfer::NONE;

    // The existing ShadingUsbWriter already validates logical content and
    // zero padding before reaching this borrowed transport.
    try {
        const int result = usb_.bulk_out(kBulkOutEndpoint, bytes, size, timeout_ms);
        if (result != static_cast<int>(size)) {
            deny_unlocked();
            return -1;
        }

        shading_transfer_ = ShadingTransfer::STATUS_PENDING;
        return result;
    } catch (...) {
        deny_exception_unlocked(OPTICBOOK4800_SITE);
        return -1;
    }
}

bool BoundedScanUsbPort::read_upload_status(std::uint8_t& status)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    status = 0;
    if (failed_ || shading_transfer_ != ShadingTransfer::STATUS_PENDING ||
        shading_status_polls_ >= kAhbCompletionPolls)
        return deny_unlocked();
    ++shading_status_polls_;
    try {
        std::uint8_t byte = 0;

        // Observed (USB-core; docs/HARDWARE.md): status index 0x18.
        if (usb_.control_in(kVendorIn, kCoreRequest, kReadValue, kCoreTransferStatusIndex,
                            &byte, 1, kControlTimeoutMs) != 1) return deny_unlocked();
        if (byte != kAhbBusyStatus && byte != kAhbCompleteStatus) return deny_unlocked();
        status = byte;
        if (byte == kAhbCompleteStatus) {
            shading_transfer_ = ShadingTransfer::NONE;
            ++shading_uploads_;
        }

        return true;
    } catch (...) { return deny_exception_unlocked(OPTICBOOK4800_SITE); }
}

void BoundedScanUsbPort::pause_ms(unsigned ms)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (failed_ || shading_transfer_ != ShadingTransfer::STATUS_PENDING || ms != kAhbCompletionPollMs) {
        deny_unlocked();
        return;
    }

    try { usb_.pause_ms(ms); } catch (...) { deny_exception_unlocked(OPTICBOOK4800_SITE); }
}

int BoundedScanUsbPort::send_image_read(const std::uint8_t* bytes,
                                               unsigned size, unsigned timeout_ms)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (failed_ || stage_ != Stage::MAIN_STARTED || image_requested_ ||
        calibration_remaining_ != 0) {
        deny_unlocked();
        return -1;
    }

    const bool calibration_complete = restored_calibration_
        ? calibration_reads_ == 0 && shading_uploads_ == 1
        : calibration_reads_ == kCalibrationStageCount && shading_uploads_ == 2;
    if (!calibration_complete || !timeout_valid(timeout_ms) ||
        !ahb_descriptor(bytes, size, kScanReadAddress, image_bytes())) {
        deny_unlocked();
        return -1;
    }

    image_requested_ = true;
    if (!await_scan_data_unlocked(kImageDataPolls)) return -1;
    try {
        const int result = usb_.control_out(kVendorOut, kAsicRequest, kAhbTransferValue, kAhbImageReadIndex,
                                             bytes, kAhbDescriptorBytes, timeout_ms);
        if (result != kAhbDescriptorBytes || !read_header_ack_unlocked()) {
            deny_unlocked();
            return -1;
        }

        image_remaining_ = image_bytes();
        return kAhbDescriptorBytes;
    } catch (...) {
        deny_exception_unlocked(OPTICBOOK4800_SITE);
        return -1;
    }
}

ChunkRead BoundedScanUsbPort::receive_image(
    std::uint8_t* out, std::size_t capacity, unsigned timeout_ms)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (failed_ || !image_requested_ || !out || !capacity ||
        capacity > kMaxBulkReadBytes || capacity > image_remaining_ || !timeout_valid(timeout_ms)) {
        deny_unlocked();
        return {ChunkStatus::FAILED, 0};
    }

    try {
        const int bytes = usb_.bulk_in(kBulkInEndpoint, out, capacity, timeout_ms);

        // Software policy, every profile: a positive short count is kept and
        // the frame reader requests the remainder (FrameAcquisition); the
        // declared total is still required. Errors and zero counts fail.
        if (bytes <= 0 || static_cast<std::size_t>(bytes) > capacity) {
            deny_unlocked();
            return {ChunkStatus::FAILED, 0};
        }

        image_remaining_ -= static_cast<std::uint32_t>(bytes);
        return {ChunkStatus::OK, static_cast<std::size_t>(bytes)};
    } catch (...) {
        deny_exception_unlocked(OPTICBOOK4800_SITE);
        return {ChunkStatus::FAILED, 0};
    }
}

} // namespace opticbook4800
