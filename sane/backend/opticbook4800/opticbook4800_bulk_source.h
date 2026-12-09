// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_BULK_SOURCE_H
#define BACKEND_OPTICBOOK4800_BULK_SOURCE_H

/**
 * @file
 * @brief Bounded main-image bulk stream for the selected GL845 profile.
 *
 * This source owns no USB device and cannot issue register, motor, AHB or
 * scan-start commands. Its bulk callback is supplied by the transport owner.
 */

#include "opticbook4800_usb_protocol.h"
#include "opticbook4800_acquisition.h"
#include "opticbook4800_image_read_reference.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace opticbook4800 {

/** @brief USB completion of the main-image AHB read request, validated by the caller. */
struct MainImageReadCompletion {
    std::uint8_t request_type;        ///< USB bmRequestType, observed 0x40.
    std::uint8_t request;             ///< Vendor bRequest, observed 0x04.
    std::uint16_t value;              ///< Vendor wValue, observed 0x0082.
    std::uint16_t index;              ///< Vendor wIndex, observed 0x0008.
    std::array<std::uint8_t, kAhbDescriptorBytes> data; ///< Address and length, little endian.
    bool successful;                  ///< Verified full USB control-OUT completion.
};

/**
 * @brief USB bulk-IN transport implemented outside the scan framing module.
 *
 * Only the endpoint and bounded data transfer are exposed. The caller must
 * enforce its own USB timeout and disconnect policies.
 */
class BulkInTransport {
public:
    virtual ~BulkInTransport() = default;

    /**
     * @brief Requests at most capacity bytes with a bounded USB timeout.
     * @return A positive, bounded OK result or a zero-byte failure.
     */
    virtual ChunkRead read_bulk(std::uint8_t endpoint, std::uint8_t* out,
                                std::size_t capacity, unsigned timeout_ms) = 0;
};

/** @brief Local state of the image byte stream, not physical scanner state. */
enum class BulkStreamState { UNARMED, READING, COMPLETE, FAILED };

/**
 * @brief Produces the exact Windows-observed main-image byte count over bulk IN.
 *
 * Works with FrameAcquisition's exact-size read logic.
 * Before the first bulk read, a separate transport owner must explicitly
 * confirm that the complete AHB control-OUT request succeeded. This class
 * does not send that request and cannot verify physical scan readiness.
 *
 * @warning No motor, STOP, HOME or scan recovery is implemented here.
 *          The transport callback can still block up to its USB timeout.
 *          Methods must run on the acquisition thread.
 */
class MainImageBulkSource final : public ChunkSource {
public:
    /**
     * @param transport Borrowed bulk transport, which must outlive this source.
     * @param reference Fully validated, profile-specific read reference.
     * @param max_transfer_bytes Bound for each bulk request (1..65536 bytes).
     * @param timeout_ms Software per-request timeout (1..10000 ms).
     * @throws std::invalid_argument For invalid framing or transfer bounds.
     */
    MainImageBulkSource(BulkInTransport& transport,
                        const MainImageReadReference& reference,
                        std::size_t max_transfer_bytes = kMaxBulkReadBytes,
                        unsigned timeout_ms = kDefaultScanTimeoutMs);

    /**
     * @brief Arms the source only after the external owner confirms USB OUT.
     * @return False (latched FAILED) on any mismatch or unsuccessful transfer.
     *         Calling again after arming or failure is forbidden.
     */
    bool confirm_image_request(const MainImageReadCompletion& completion) noexcept;

    /**
     * @brief Checks the expected AHB header without arming or sending USB.
     *
     * A caller must check this before transmitting the control-OUT request;
     * otherwise a mismatched source could be detected only after the write.
     */
    bool accepts_image_request(const MainImageReadCompletion& completion) const noexcept;

    /** @brief Reads up to the remaining frame size; no other endpoint is used. */
    ChunkRead read(std::uint8_t* out, std::size_t capacity) override;

    BulkStreamState state() const noexcept { return state_; }
    /** Raw bytes still budgeted for this armed image stream. */
    std::uint32_t remaining_bytes() const noexcept { return remaining_bytes_; }

private:
    BulkInTransport& transport_;
    MainImageReadReference reference_;
    std::size_t max_transfer_bytes_;
    unsigned timeout_ms_;
    std::uint32_t remaining_bytes_;
    BulkStreamState state_ = BulkStreamState::UNARMED;
};

} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_BULK_SOURCE_H
