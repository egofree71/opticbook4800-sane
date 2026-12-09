// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_H
#define BACKEND_OPTICBOOK4800_H

#include <cstdint>

namespace opticbook4800 {

/** @brief Register-derived horizontal acquisition geometry. */
struct HorizontalWindow {
    std::uint32_t dpihw;        ///< REG05 hardware horizontal DPI, not vertical DPI.
    std::uint32_t dpiset;       ///< REG2C/2D horizontal DPI setting.
    std::uint32_t start_pixel;  ///< REG30/31 first raw pixel coordinate.
    std::uint32_t end_pixel;    ///< REG32/33 exclusive raw pixel coordinate.
};

/**
 * @brief Calculates the raw width of an observed GL845 horizontal window.
 *
 * Supports DPIHW=1200 and DPISET=400/600/1200 only. This arithmetic does not
 * validate the safety of a physical scan configuration or arbitrary crop.
 *
 * @param window Register-derived horizontal window and DPI settings.
 * @return Raw width in pixels, before any presentation crop or scaling.
 * @throws std::invalid_argument If settings or width are unsupported,
 *         fractional, empty or outside the observed register range.
 */
std::uint32_t calculate_raw_width(const HorizontalWindow& window);

} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_H
