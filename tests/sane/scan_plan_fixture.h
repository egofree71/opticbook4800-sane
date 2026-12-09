// SPDX-License-Identifier: GPL-2.0-or-later

#ifndef OPTICBOOK4800_SCAN_PLAN_FIXTURE_H
#define OPTICBOOK4800_SCAN_PLAN_FIXTURE_H

#include "../../sane/backend/opticbook4800/opticbook4800_scan_plan.h"

namespace opticbook4800 {

// Explicit test fixture for the historical captured crop or native platen.
inline ScanPlan fixture_scan_plan(ScanProfile area = ScanProfile::CAPTURED_CROP,
                                  MainStartMode mode = MainStartMode::RGB)
{
    return make_scan_plan(area, mode, 0);
}

// Shared lifetime for RGB captured-crop unit fixtures borrowing a plan.
inline const ScanPlan& captured_rgb_plan()
{
    static const auto plan = fixture_scan_plan();
    return plan;
}

/**
 * @brief Direct positioning from the LockPosition origin, in motor quarter-steps.
 *
 * Observed in successive Windows pages, except RGB1200 (derived from
 * the confirmed calibration and gray positioning distances).
 * 200 dpi uses the 300-dpi hardware profile; B&W uses GRAY.
 * Returns zero for unsupported historical profiles/modes.
 */
inline std::uint32_t reference_direct_home_feed(ScanProfile area, MainStartMode mode) noexcept
{
    if (mode != MainStartMode::RGB && mode != MainStartMode::GRAY) return 0;
    const bool gray = mode == MainStartMode::GRAY;
    switch (area) {
    case ScanProfile::FULL_PLATEN_100:
    case ScanProfile::FULL_PLATEN_150:
    case ScanProfile::FULL_PLATEN_300: return gray ? 2856 : 2808;
    case ScanProfile::FULL_PLATEN_600: return gray ? 3104 : 3056;
    case ScanProfile::FULL_PLATEN_1200: return gray ? 3140 : 3096;
    default: return 0;
    }
}

} // namespace opticbook4800

#endif
