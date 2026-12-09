// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_SANE_GEOMETRY_H
#define BACKEND_OPTICBOOK4800_SANE_GEOMETRY_H

/**
 * @file
 * @brief Scan-area selection for the OpticBook 4800 SANE interface.
 *
 * Header-only, no SANE or USB dependency. Coordinates are SANE fixed-point
 * millimetres (16.16, as SANE_Fixed) measured on the complete, processed
 * platen image at the requested presentation resolution:
 *
 *  - origin (0, 0): first pixel of the first aligned line, i.e. the left
 *    sensor column and the scan-start (HOME-side) edge, the orientation of
 *    the vendor output image (Linux/Windows comparison: no shift or flip);
 *  - x grows along the sensor line, y in the carriage travel direction;
 *  - the full surface is exactly width_px x height_px pixels, the Windows
 *    page of 8.5 x 11.7 inches (2550 x 3510 at 300 dpi: 215.9 mm x
 *    297.18 mm); see page_lines().
 *
 * Pixel edges: a coordinate c (mm) maps to the pixel edge
 * round(c * dpi / 25.4), computed exactly in integers. A rectangle covers
 * pixel columns [x0, x1) and lines [y0, y1). It is valid only when
 * x1 > x0 and y1 > y0 after rounding; nothing is swapped or enlarged.
 * The SANE start additionally checks 12.7 mm minimum on both fixed-point axes.
 *
 * The selection is passed to acquisition planning in presented coordinates.
 */

#include "opticbook4800_scan_plan.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <vector>

namespace opticbook4800 {

/** SANE_Fixed scale (SANE_FIXED_SCALE_SHIFT = 16). */
constexpr std::int64_t kFixedOne = 65536;
// Exact unit conversion: 25.4 mm/inch expressed in tenths of a millimetre.
constexpr std::int64_t kTenthsMmPerInch = 254;
constexpr std::int64_t kTenthsPerMm = 10;

// SANE_FIX truncates 12.7 mm; accept that exact representable value.
constexpr std::int64_t kMinimumSelectionFixed = 127 * kFixedOne / 10;

/**
 * Pixel edge nearest to a fixed-point millimetre coordinate, clamped to
 * [0, limit]. Exact integer arithmetic: px = round(c * dpi * kTenthsPerMm / 254).
 */
inline std::uint32_t pixel_edge(std::int32_t fixed_mm, std::uint32_t dpi, std::uint32_t limit)
{
    if (fixed_mm <= 0) return 0;
    const std::int64_t numerator = static_cast<std::int64_t>(fixed_mm) * dpi * kTenthsPerMm;
    const std::int64_t denominator = kTenthsMmPerInch * kFixedOne;
    const std::int64_t px = (numerator + denominator / 2) / denominator;
    return px >= limit ? limit : static_cast<std::uint32_t>(px);
}

/**
 * Largest fixed-point coordinate, i.e. the far edge of the surface; it maps
 * back exactly to `pixels` through pixel_edge().
 */
inline std::int32_t max_fixed_mm(std::uint32_t pixels, std::uint32_t dpi)
{
    const std::int64_t numerator = static_cast<std::int64_t>(pixels) * kTenthsMmPerInch * kFixedOne;
    const std::int64_t denominator = static_cast<std::int64_t>(dpi) * kTenthsPerMm;
    return static_cast<std::int32_t>((numerator + denominator / 2) / denominator);
}

/** Rectangle from the four SANE geometry values (no swap, no enlargement). */
inline PixelRect pixel_rect(const PlatenGeometry& platen, std::int32_t tl_x, std::int32_t tl_y,
                            std::int32_t br_x, std::int32_t br_y)
{
    PixelRect rect;
    rect.x0 = pixel_edge(tl_x, platen.dpi, platen.width_px);
    rect.y0 = pixel_edge(tl_y, platen.dpi, platen.height_px);
    rect.x1 = pixel_edge(br_x, platen.dpi, platen.width_px);
    rect.y1 = pixel_edge(br_y, platen.dpi, platen.height_px);
    return rect;
}

} // namespace opticbook4800

#endif
