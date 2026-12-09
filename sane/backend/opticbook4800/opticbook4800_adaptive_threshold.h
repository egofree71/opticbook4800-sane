// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_ADAPTIVE_THRESHOLD_H
#define BACKEND_OPTICBOOK4800_ADAPTIVE_THRESHOLD_H

#include <cstddef>
#include <cstdint>
#include <vector>

namespace opticbook4800 {

/** Odd window approximating 3 mm at an integer output resolution (100..1200 dpi).
 * @throws std::invalid_argument for an unsupported resolution.
 */
unsigned adaptive_window(unsigned dpi);

/**
 * @brief Streaming Sauvola threshold on the cropped, presented gray8 rectangle.
 *
 * Replicates all four rectangle borders. Each input row is copied before any
 * destination write, so the caller may pack into the original frame allocation.
 * All scratch is reserved in the constructor; no allocation in the valid row
 * processing path. One instance belongs to one scan and one presentation thread.
 */
class AdaptiveThreshold {
public:
    /** @param width Crop width in pixels, positive.
     * @param height Crop height in lines, positive.
     * @param dpi Output resolution (integer 100..1200 dpi).
     * @throws std::invalid_argument for invalid geometry/resolution.
     * @throws std::bad_alloc if scratch cannot be reserved.
     */
    AdaptiveThreshold(unsigned width, unsigned height, unsigned dpi);

    /** Consume exactly one complete cropped gray row, in order.
     * @param gray Readable width samples.
     * @param packed Writable ceil(width/8) bytes for the next output row.
     * @return True if that row was emitted; otherwise packed is untouched.
     * @pre Fewer than height input rows have been consumed.
     */
    bool push(const std::uint8_t* gray, std::uint8_t* packed);

    /** Emit the next pending bottom row using replicated borders.
     * @return True if a row was emitted, false when all rows are complete.
     * @pre All real gray rows have been consumed.
     * @param packed Same output format as push(): MSB first, 1 black, white padding.
     */
    bool finish_row(std::uint8_t* packed);

    unsigned rows_written() const noexcept { return written_; }
    /** Payload bytes reserved for the ring and column accumulators. */
    std::size_t working_bytes() const noexcept;

private:
    const std::uint8_t* row(unsigned index) const noexcept;
    void remove_oldest() noexcept;
    void add(const std::uint8_t* samples, unsigned weight) noexcept;
    void emit(std::uint8_t* packed) noexcept;

    const unsigned width_, height_, window_, radius_;
    const double inverse_area_;
    std::vector<std::uint8_t> ring_;
    std::vector<std::uint32_t> sums_, squares_;
    unsigned consumed_ = 0; ///< Real gray rows copied.
    unsigned advanced_ = 0; ///< Real plus replicated bottom rows added.
    unsigned written_ = 0;
};

} // namespace opticbook4800

#endif
