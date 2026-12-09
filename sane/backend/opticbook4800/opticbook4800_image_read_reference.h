// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_IMAGE_READ_REFERENCE_H
#define BACKEND_OPTICBOOK4800_IMAGE_READ_REFERENCE_H

/**
 * @file
 * @brief Profile-derived Windows main-image AHB/bulk-read reference.
 *
 * Observed (USB, RGB/gray/B&W 300 dpi): after main-scan start, an eight-byte
 * AHB read descriptor requests address 0x10000000 (wIndex=0x08); image data
 * follows on bulk IN 0x81. This module describes the transfer without I/O.
 */

#include "opticbook4800_registers.h"
#include "opticbook4800_usb_protocol.h"
#include "opticbook4800_scan_plan.h"

#include <array>
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace opticbook4800 {

/**
 * @brief Read-only description of one observed image transfer and its SDRAM
 *        register context, derived from a complete captured main-start state.
 *
 * REG20 is the Windows-emitted BUFSEL byte, REG35..37 encode MAXWD and
 * REGF8 describes the observed bank selection. These are not universal
 * GL845 memory settings, and the struct has no SANE/USB writer interface.
 */
struct MainImageReadReference {
    std::uint16_t usb_value;          ///< Vendor OUT wValue, observed 0x0082.
    std::uint16_t usb_index;          ///< Vendor OUT wIndex, observed 0x0008.
    std::uint32_t ahb_address;        ///< Image buffer address, observed 0x10000000.
    std::uint32_t declared_bytes;     ///< LE byte count in the AHB read descriptor.
    std::uint8_t bulk_in_endpoint;    ///< Image data completion endpoint 0x81.
    std::uint8_t reg20_bufsel;        ///< Windows byte, not a validated Linux threshold.
    std::uint32_t reg35_37_maxwd;     ///< Captured 24-bit MAXWD register value.
    std::uint8_t regf8_bank;          ///< Captured SDRAM bank selection byte.
    ScanProfile area;                ///< Calibration/window identity.
    MainStartMode mode;              ///< Hardware stream class.
    unsigned requested;              ///< Isotropic request, zero for a reference fixture.
    PixelRect rectangle;             ///< Selected output extent; empty for historical fixtures.

    /** @brief Eight bytes observed in the control-OUT AHB read descriptor. */
    std::array<std::uint8_t, kAhbDescriptorBytes> descriptor_bytes() const noexcept
    {
        return {{
            static_cast<std::uint8_t>(ahb_address & 0xff),
            static_cast<std::uint8_t>((ahb_address >> 8) & 0xff),
            static_cast<std::uint8_t>((ahb_address >> 16) & 0xff),
            static_cast<std::uint8_t>((ahb_address >> 24) & 0xff),
            static_cast<std::uint8_t>(declared_bytes & 0xff),
            static_cast<std::uint8_t>((declared_bytes >> 8) & 0xff),
            static_cast<std::uint8_t>((declared_bytes >> 16) & 0xff),
            static_cast<std::uint8_t>((declared_bytes >> 24) & 0xff)
        }};
    }
};

namespace detail {
/**
 * @brief Verify raw dimensions and construct the exact transport descriptor.
 * @pre Caller already compared the entire snapshot to its expected register set.
 * @throws std::invalid_argument For contradictory line count or raw byte budget.
 */
inline MainImageReadReference checked_image_read_reference(
    const MainStartSnapshot& asic, const MainStartFrame& frame, MainStartMode mode,
    ScanProfile area, unsigned requested, const PixelRect& rectangle = PixelRect())
{
    const std::uint64_t count = static_cast<std::uint64_t>(frame.width_pixels) *
                                frame.raw_lines * frame.bytes_per_pixel;
    if (count == 0 || count != frame.declared_bytes ||
        count > std::numeric_limits<std::uint32_t>::max())
        throw std::invalid_argument("Main-image geometry/USB count contradiction");
    // Observed (USB, 300 dpi): REG25..27 is a 24-bit raw line count. The
    // snapshot contains the two nonzero-capable low bytes; the high byte
    // is zero in these captures and is not synthesized as a register write.
    if ((static_cast<std::uint32_t>(asic.value(0x26)) << 8 | asic.value(0x27)) !=
        frame.raw_lines)
        throw std::invalid_argument("Captured line count differs from raw frame");
    const auto maxwd = (static_cast<std::uint32_t>(asic.value(gl845::REG_MAXWD)) << 16) |
                       (static_cast<std::uint32_t>(asic.value(gl845::REG_MAXWD_MID)) << 8) |
                       asic.value(gl845::REG_MAXWD_LOW);
    return {kAhbTransferValue, kAhbImageReadIndex, kScanReadAddress,
            static_cast<std::uint32_t>(count), kBulkInEndpoint,
            asic.value(gl845::REG_BUFSEL), maxwd, asic.value(gl845::REG_0xF8), area, mode,
            requested, rectangle};
}
} // namespace detail

/** @brief Independent historical reference, for checking captured/synthetic snapshots. */
inline MainImageReadReference main_image_read_reference(
    const MainStartSnapshot& asic, MainStartMode mode,
    ScanProfile area = ScanProfile::CAPTURED_CROP)
{
    if (!compare_main_start(asic, mode, area).matches())
        throw std::invalid_argument("Main-image transport needs full captured start evidence");
    return detail::checked_image_read_reference(asic, main_start_frame(mode, area), mode, area, 0);
}

/**
 * @brief Constructs the exact checked transfer reference from the chosen plan.
 * @param asic Complete start register snapshot; before starting, only REG01.SCAN
 * may be synthesized from the strictly verified ready state.
 * @param plan Validated acquisition plan shared with the owner.
 * @throws std::invalid_argument On a contradictory snapshot or transfer geometry.
 */
inline MainImageReadReference main_image_read_reference(
    const MainStartSnapshot& asic, const ScanPlan& plan)
{
    if (!compare_main_start(asic, plan).matches())
        throw std::invalid_argument("Main-image transport needs full captured start evidence");
    return detail::checked_image_read_reference(asic, plan.frame, plan.mode, plan.area,
        full_platen(plan.area) ? plan.requested : 0u,
        full_platen(plan.area) ? PixelRect(plan.output_x0, plan.output_y0,
            plan.output_x0 + plan.output_width, plan.output_y0 + plan.output_lines) : PixelRect());
}

} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_IMAGE_READ_REFERENCE_H
