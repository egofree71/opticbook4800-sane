// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_IMAGE_MODES_H
#define BACKEND_OPTICBOOK4800_IMAGE_MODES_H

/**
 * @file
 * @brief SANE output modes and resolutions: host-side rendering.
 *
 * No SANE, USB or hardware dependency. As the Windows driver
 * does (docs/HARDWARE.md, "Scan modes at 300 dpi"):
 *  - Color: hardware RGB acquisition, lane-aligned RGB8 frame;
 *  - Gray: hardware gray acquisition, one 8-bit G-channel sample per pixel;
 *  - Black & White: the same hardware gray acquisition, thresholded here.
 *
 * Observed (USB, Windows 300/600 dpi): gray and B&W streams are identical
 * 8-bit gray (REG04=0x2A, FILTER=G); the 1-bit image is made by the host.
 * With automatic threshold off, black = (sample <= 128) matched every pixel
 * of a 300-dpi page. No gamma or filter is applied. Optional adaptive
 * thresholding is a separate host transform (opticbook4800_adaptive_threshold.h).
 */

#include "opticbook4800_scan_plan.h"
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <vector>

namespace opticbook4800 {

/** Output frame of the SANE backend. */
enum class ImageMode {
    COLOR,        ///< SANE_FRAME_RGB, depth 8, from the RGB acquisition.
    GRAY,         ///< SANE_FRAME_GRAY, depth 8, from the gray acquisition.
    BLACK_WHITE   ///< SANE_FRAME_GRAY, depth 1: thresholded gray acquisition.
};

/**
 * @brief Default black-and-white threshold: minimum sample rendered white.
 *
 * 129 reproduces the observed Windows text mode without automatic threshold
 * (black for samples 0..128).
 */
constexpr std::uint8_t kDefaultBlackWhiteThreshold = 129;

/** @brief Bytes per pixel of the hardware frame acquired for @p mode. */
inline unsigned acquired_bytes_per_pixel(ImageMode mode)
{
    switch (mode) {
    case ImageMode::COLOR: return 3;
    case ImageMode::GRAY:
    case ImageMode::BLACK_WHITE: return 1;
    }

    throw std::invalid_argument("Unknown image mode");
}

/** @brief Bytes in one output line of @p width pixels (SANE packing). */
inline std::size_t mode_bytes_per_line(ImageMode mode, std::uint32_t width)
{
    switch (mode) {
    case ImageMode::COLOR: return static_cast<std::size_t>(width) * 3u;
    case ImageMode::GRAY: return width;
    case ImageMode::BLACK_WHITE: return (static_cast<std::size_t>(width) + 7u) / 8u;
    }

    throw std::invalid_argument("Unknown image mode");
}

/**
 * @brief Packs one gray8 row to SANE 1-bit format (MSB first, white padding).
 * @param gray Readable row of @p width samples.
 * @param packed Writable row of ceil(width/8) bytes. May overlap gray if
 *        its first byte is not later than the first gray sample.
 * @param threshold Minimum white sample.
 */
void pack_black_white_row(const std::uint8_t* gray, std::uint8_t* packed,
                          unsigned width, std::uint8_t threshold);

/** @brief Whole-frame reference for tests: integer area reduction, Y before X.
 * The output is compacted into the input allocation. Explicit output sizes
 * must fit entirely in the input at the stated sampling densities.
 * Kept beside the shared private row kernels to verify their arithmetic
 * independently of the progressive scheduling in ScanPresentation.
 */
void reduce_area_in_place(std::vector<std::uint8_t>& pixels, unsigned width, unsigned rows,
                          unsigned channels, unsigned x_dpi, unsigned y_dpi,
                          unsigned requested, unsigned out_width, unsigned out_rows);

/**
 * @brief Presents successive complete raw rows in the existing frame allocation.
 *
 * Only the prefix identified by @p ready_bytes may be read or modified.
 * Completed output rows are immutable to this renderer; their storage may be
 * compacted further by the consumer. The producer must not resize the frame.
 * All working storage is reserved before acquisition.
 */
class ScanPresentation {
public:
    /** @brief Validates a scan plan and allocates row scratch and weights. */
    explicit ScanPresentation(const ScanPlan& plan);
    /**
     * @param raw Stable raw frame allocation, including unreceived storage.
     * @param ready_bytes Monotonic raw byte watermark (may end in a partial row).
     * @return Number of complete presented rows, cumulative from the output rectangle origin.
     */
    unsigned advance(std::vector<std::uint8_t>& raw, std::size_t ready_bytes);
private:
    struct Span { unsigned first, last, first_weight, last_weight; };
    struct Shift { unsigned row, fraction; };
    ScanPlan plan_;
    std::vector<Span> x_spans_, y_spans_;
    std::vector<std::uint32_t> sum_;
    Shift shifts_[2][3]{};
    bool fractional_ = false;
    unsigned aligned_ = 0, presented_ = 0;
};

} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_IMAGE_MODES_H
