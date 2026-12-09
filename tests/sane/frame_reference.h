// SPDX-License-Identifier: GPL-2.0-or-later

#pragma once
/** @file @brief Whole-frame helpers for the host-image regression tests.
 * These references exercise geometry and the shared row kernels without
 * duplicating their arithmetic. Independent pixel oracles remain in the tests.
 */
#include "../../sane/backend/opticbook4800/opticbook4800_image_modes.h"
#include "../../sane/backend/opticbook4800/opticbook4800_sane_geometry.h"
#include <cstring>

namespace opticbook4800 {
/** Retains the half-open crop in a complete RGB8/Gray8 frame, in place. */
inline void crop_frame_in_place(std::vector<std::uint8_t>& image,
                                const PlatenGeometry& platen, const PixelRect& rect,
                                unsigned bytes_per_pixel)
{
    if (bytes_per_pixel != 1 && bytes_per_pixel != 3)
        throw std::invalid_argument("Unsupported pixel size");
    const std::size_t line = static_cast<std::size_t>(platen.width_px) * bytes_per_pixel;
    if (image.size() != line * platen.height_px || !rect.valid() ||
        rect.x1 > platen.width_px || rect.y1 > platen.height_px)
        throw std::invalid_argument("Invalid crop or frame geometry");
    const std::size_t out_line = static_cast<std::size_t>(rect.width()) * bytes_per_pixel;
    for (std::uint32_t y = 0; y < rect.height(); ++y) {
        std::memmove(image.data() + y * out_line,
                     image.data() + (rect.y0 + y) * line + rect.x0 * bytes_per_pixel,
                     out_line);
    }
    image.resize(out_line * rect.height());
}

/** Presents a complete raw frame using the production row renderer. */
inline void present_scan_in_place(std::vector<std::uint8_t>& raw, const ScanPlan& plan)
{
    ScanPresentation presentation(plan);
    if (presentation.advance(raw, raw.size()) != plan.output_lines)
        throw std::invalid_argument("Incomplete raw frame");
    raw.resize(static_cast<std::size_t>(plan.output_width)*plan.output_lines*plan.frame.bytes_per_pixel);
}

/** Packs complete gray8 rows to SANE 1-bit format, without in-place overlap. */
inline std::vector<std::uint8_t> render_black_white(const std::vector<std::uint8_t>& gray,
                                                   std::uint32_t width, std::uint32_t height,
                                                   std::uint8_t threshold)
{
    if (gray.size() != static_cast<std::size_t>(width) * height)
        throw std::invalid_argument("Gray frame size does not match its geometry");
    const std::size_t out_line = mode_bytes_per_line(ImageMode::BLACK_WHITE, width);
    std::vector<std::uint8_t> out(out_line * height, 0);
    for (std::uint32_t y = 0; y < height; ++y)
        pack_black_white_row(gray.data()+static_cast<std::size_t>(y)*width,
                             out.data()+y*out_line, width, threshold);
    return out;
}
} // namespace opticbook4800
