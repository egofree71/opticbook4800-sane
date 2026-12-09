// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/**
 * @file
 * @brief Exact-size frame acquisition over an abstract chunk source.
 *
 * Assembles short reads and handles failure and byte-count
 * limits without depending on a USB transport.
 */

#include "opticbook4800_acquisition.h"

#include <limits>
#include <stdexcept>

namespace opticbook4800 {

FrameAcquisition::FrameAcquisition(ChunkSource& source, std::uint64_t frame_bytes)
    : source_(source), frame_bytes_(frame_bytes)
{
    // The observed main-image request uses a 32-bit byte-count field.
    if (frame_bytes == 0 || frame_bytes > std::numeric_limits<std::uint32_t>::max()) {
        throw std::invalid_argument("Invalid declared raw frame size");
    }
}

bool FrameAcquisition::read_exact(std::size_t size, std::uint8_t* out)
{
    if (state_ != AcquisitionState::READY && state_ != AcquisitionState::READING)
        return false;
    if (size == 0 || out == nullptr ||
        static_cast<std::uint64_t>(size) > frame_bytes_ - received_bytes_) {
        state_ = AcquisitionState::FAILED;
        return false;
    }

    std::size_t filled = 0;
    while (filled < size) {
        ChunkRead result;
        try {
            result = source_.read(out + filled, size - filled);
        } catch (...) {
            state_ = AcquisitionState::FAILED;
            throw;
        }

        // A source must make bounded forward progress on every successful call.
        if (result.status != ChunkStatus::OK || result.bytes == 0 ||
            result.bytes > size - filled) {
            state_ = AcquisitionState::FAILED;
            return false;
        }

        filled += result.bytes;
        received_bytes_ += result.bytes;
        state_ = AcquisitionState::READING;
    }

    if (received_bytes_ == frame_bytes_)
        state_ = AcquisitionState::COMPLETE;
    return true;
}

} // namespace opticbook4800
