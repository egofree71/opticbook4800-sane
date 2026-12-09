// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/**
 * @file
 * @brief Raw width of a GL845 horizontal window (REG05, REG2C-2D, REG30-33).
 *
 * Pure arithmetic on register values already read; no scanner access.
 */

#include "opticbook4800.h"

#include <stdexcept>

namespace opticbook4800 {

std::uint32_t calculate_raw_width(const HorizontalWindow& window)
{
    if (window.dpihw != 1200 ||
        (window.dpiset != 400 && window.dpiset != 600 && window.dpiset != 1200)) {
        throw std::invalid_argument("Unverified horizontal DPI settings");
    }

    if (window.start_pixel > 0xffff || window.end_pixel > 0xffff ||
        window.end_pixel <= window.start_pixel) {
        throw std::invalid_argument("Invalid horizontal pixel window");
    }

    // Observed width relation: (ENDPIXEL - STRPIXEL) * DPISET / DPIHW.
    // Reject fractional widths rather than silently rounding register data.
    const std::uint64_t numerator =
        static_cast<std::uint64_t>(window.end_pixel - window.start_pixel) * window.dpiset;
    if (numerator % window.dpihw != 0) {
        throw std::invalid_argument("Horizontal window yields fractional pixels");
    }

    const std::uint64_t width = numerator / window.dpihw;
    if (width == 0 || width > 0xffff) {
        throw std::invalid_argument("Horizontal width outside observed register range");
    }

    return static_cast<std::uint32_t>(width);
}

} // namespace opticbook4800
