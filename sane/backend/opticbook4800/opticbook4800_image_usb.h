// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_IMAGE_USB_H
#define BACKEND_OPTICBOOK4800_IMAGE_USB_H

/**
 * @file
 * @brief Bounded image AHB request and USB bulk-IN bridge for ScanPipeline.
 *
 * Implements the USB image transport; the session owns device discovery,
 * calibration, scan start and recovery.
 */

#include "opticbook4800_bulk_source.h"

#include <cstddef>
#include <cstdint>

namespace opticbook4800 {

// Observed (USB, seven Windows cancellations): one high-speed image packet
// is drained before closing a still-outstanding AHB read (HARDWARE.md).
constexpr std::size_t kCancelImagePacketBytes = 512;

/**
 * @brief Narrow I/O capability for the AHB image request and image endpoint.
 *
 * The session owner must establish initialization, calibration and scan
 * readiness; transport completion establishes neither mechanical nor analog readiness.
 */
class ImageUsbPort {
public:
    virtual ~ImageUsbPort() = default;

    /**
     * @brief Sends exactly one AHB image read descriptor.
     * @return USB transferred data length, or a negative transport error.
     *         A short result is a failure and must not be retried automatically.
     */
    virtual int send_image_read(const std::uint8_t* descriptor, unsigned size,
                                unsigned timeout_ms) = 0;

    /**
     * @brief Reads from the image bulk endpoint, with a bounded timeout.
     * @return OK only for a positive amount of data not exceeding capacity.
     */
    virtual ChunkRead receive_image(std::uint8_t* data, std::size_t capacity,
                                    unsigned timeout_ms) = 0;

    /** Worker-only, after a successful image block with unfinished AHB data.
     * True only after the cancelled transfer and HOME/idle are confirmed.
     * A failure must latch the session; no retry or alternative movement. */
    virtual bool cancel_image_and_rest() { return false; }
};

/**
 * @brief Connects the vendor AHB request to MainImageBulkSource's bulk reader.
 *
 * @pre The session owner has started the acquisition; an idle E1 state
 * is insufficient. AHB reads do not start the motor.
 * This instance must outlive its MainImageBulkSource. Recovery belongs to
 * the session owner.
 */
class MainImageUsbBridge final : public BulkInTransport {
public:
    /** @brief Borrows the bounded image port for a single AHB request and its bulk reads. */
    explicit MainImageUsbBridge(ImageUsbPort& port) noexcept : port_(port) {}

    /**
     * @brief Sends the exact profile-specific image-read request once and arms source.
     * @return True only after eight descriptor bytes were transmitted and
     *         MainImageBulkSource validated the request; otherwise latch failure.
     * @pre The session owner has started the acquisition.
     */
    bool arm(MainImageBulkSource& source, const MainImageReadReference& reference);

    /** @brief Relays only bounded bulk reads to the borrowed I/O capability. */
    ChunkRead read_bulk(std::uint8_t endpoint, std::uint8_t* out,
                        std::size_t capacity, unsigned timeout_ms) override;

private:
    ImageUsbPort& port_;
    bool request_attempted_ = false;
    bool request_accepted_ = false;
};

} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_IMAGE_USB_H
