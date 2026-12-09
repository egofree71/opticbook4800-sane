// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_ACQUISITION_H
#define BACKEND_OPTICBOOK4800_ACQUISITION_H

#include <cstddef>
#include <cstdint>

namespace opticbook4800 {

/** @brief Outcome of one bounded, device-independent byte-source request. */
enum class ChunkStatus {
    OK,
    FAILED
};

/**
 * @brief Result of a byte-source request.
 *
 * On OK, bytes is the positive number of bytes written, at most the
 * requested capacity. Other statuses must report zero bytes.
 */
struct ChunkRead {
    ChunkStatus status;
    std::size_t bytes;
};

/**
 * @brief Producer of raw bytes, independent of USB and SANE.
 *
 * An implementation must never write more than capacity bytes. A successful
 * call may return fewer bytes than requested. A hardware-backed
 * implementation must provide its own bounded I/O and recovery policy.
 */
class ChunkSource {
public:
    virtual ~ChunkSource() = default;

    /**
     * @brief Reads up to capacity bytes into out.
     * @param out Writable buffer of capacity bytes.
     * @param capacity Maximum bytes the source may write.
     * @return A positive-length OK result, or a zero-length failure.
     */
    virtual ChunkRead read(std::uint8_t* out, std::size_t capacity) = 0;
};

/** @brief Software-only state of one declared raw-image frame. */
enum class AcquisitionState {
    READY,
    READING,
    COMPLETE,
    FAILED
};

/**
 * @brief Assembles exact-length reads from a potentially fragmented source.
 *
 * The caller must supply a previously validated raw main-image byte count.
 * I/O is delegated to the source. This class is not thread-safe.
 * Errors are terminal; any partially filled destination
 * buffer must be discarded after a failed read.
 */
class FrameAcquisition {
public:
    /**
     * @param source Byte producer; must outlive this session.
     * @param frame_bytes Complete declared raw frame size (1 to UINT32_MAX).
     * @throws std::invalid_argument If the declared frame size is invalid.
     */
    FrameAcquisition(ChunkSource& source, std::uint64_t frame_bytes);
    FrameAcquisition(const FrameAcquisition&) = delete;
    FrameAcquisition& operator=(const FrameAcquisition&) = delete;

    /**
     * @brief Fills exactly size bytes, potentially using several source calls.
     *
     * A zero-byte success, invalid result, too-large request or source error
     * fails the session. Once terminal,
     * no new source reads are attempted. Source exceptions propagate after
     * marking the frame FAILED. The caller must discard out on false.
     *
     * @param size Nonzero byte count within the remaining declared frame.
     * @param out Writable buffer of at least size bytes, never null.
     * @return True only if all requested bytes were received.
     */
    bool read_exact(std::size_t size, std::uint8_t* out);

    AcquisitionState state() const noexcept { return state_; }
    /**
     * Number of frame bytes accepted by successful underlying reads, including those before a
     * later failure.
     */
    std::uint64_t received_bytes() const noexcept { return received_bytes_; }

private:
    ChunkSource& source_;
    std::uint64_t frame_bytes_;
    std::uint64_t received_bytes_ = 0;
    AcquisitionState state_ = AcquisitionState::READY;
};

} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_ACQUISITION_H
