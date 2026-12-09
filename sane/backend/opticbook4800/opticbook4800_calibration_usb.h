// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_CALIBRATION_USB_H
#define BACKEND_OPTICBOOK4800_CALIBRATION_USB_H

/**
 * @file
 * @brief Bounded AHB/bulk-IN transport for previously started calibration reads.
 *
 * Derived from USB observations at 300 dpi. The caller starts calibration
 * and owns shading upload and motion sequencing.
 */

#include "opticbook4800_usb_protocol.h"
#include "opticbook4800_acquisition.h"
#include "opticbook4800_shading.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace opticbook4800 {

/** Each stage has its own independently acknowledged AHB read. */
enum class CalibrationReadStage { PRELIMINARY_ONE_LINE, DARK, BRIGHT };
enum class CalibrationUsbState { UNARMED, READING, COMPLETE, FAILED };

/**
 * @brief Borrowed USB capability limited to calibration AHB read and bulk IN.
 *
 * The AHB request is a vendor control-OUT, even though its purpose is to
 * request data. A separately reviewed owner must safely start the appropriate
 * calibration action and serialize all USB transfers before arm() is called.
 */
class CalibrationUsbPort {
public:
    virtual ~CalibrationUsbPort() = default;
    /** @return Number of descriptor bytes transferred, or a negative error. */
    virtual int send_calibration_read(const std::uint8_t* descriptor,
                                      unsigned size, unsigned timeout_ms) = 0;
    /** @return Positive bounded bytes or a zero-byte failure. */
    virtual ChunkRead receive_calibration(std::uint8_t* out, std::size_t capacity,
                                          unsigned timeout_ms) = 0;
};

/**
 * @brief Exposes exactly one preliminary, dark or bright read as ChunkSource.
 *
 * Observed (USB, 300 dpi): control-OUT 40/04/0082/0000 requests address
 * 0x10000000; bulk IN 0x81 returns width * 3 lanes * 2 bytes * 1/32/48 rows.
 * Single-use: a short control-OUT, bad data or timeout is terminal, with
 * no retry or STOP. The caller owns calibration and motion sequencing;
 * AHB acceptance alone does not establish scan safety.
 */
class CalibrationUsbReadSource final : public ChunkSource {
public:
    /**
     * @param port Borrowed USB port, kept alive by the caller.
     * @param stage The externally started preliminary/dark/bright scan action.
     * Observed (USB): preliminary reads use 512 or 2597 pixels at 300 dpi,
     * or 5194/10388 pixels for the 600/1200-dpi wide lines.
     * @param width_pixels Raw sensor width (dark/bright 1..10200), not
     *        presentation crop.
     * @param max_transfer_bytes Maximum individual bulk request (1..65536).
     * @param timeout_ms Per-transfer timeout (1..10000 ms).
     * @throws std::invalid_argument On unsupported geometry or bounds.
     */
    CalibrationUsbReadSource(CalibrationUsbPort& port, CalibrationReadStage stage,
                                std::uint32_t width_pixels,
                                std::size_t max_transfer_bytes = kMaxBulkReadBytes,
                                unsigned timeout_ms = kDefaultScanTimeoutMs);

    /** @brief Send one validated AHB descriptor after an audited scan action. */
    bool arm();
    /** @copydoc ChunkSource::read */
    ChunkRead read(std::uint8_t* out, std::size_t capacity) override;

    CalibrationUsbState state() const noexcept { return state_; }
    /** Number of calibration payload bytes still expected. */
    std::uint32_t remaining_bytes() const noexcept { return remaining_bytes_; }
    /** Total raw RGB16 byte count for this calibration stage. */
    std::uint32_t expected_bytes() const noexcept { return expected_bytes_; }

private:
    CalibrationUsbPort& port_;
    std::uint32_t expected_bytes_;
    std::uint32_t remaining_bytes_;
    std::size_t max_transfer_bytes_;
    unsigned timeout_ms_;
    CalibrationUsbState state_ = CalibrationUsbState::UNARMED;
};

/** @brief Receive the entire armed RGB16 frame in bounded 64-KiB blocks.
 *  On failure the caller must discard the destination; never retries an AHB request.
 */
bool read_calibration_samples(CalibrationUsbReadSource& source,
                              std::vector<std::uint8_t>& data);

} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_CALIBRATION_USB_H
