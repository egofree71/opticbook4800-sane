// SPDX-License-Identifier: GPL-2.0-or-later

/** @file @brief Synthetic partition regression adapted from the independent 0.1.8 audit.
 * Checks incremental presentation against the whole-frame implementation
 * for all 2202 resolution/mode plans. No USB or physical image is involved.
 */
#include "scan_plan_fixture.h"
#include "opticbook4800_image_modes.h"
#include "frame_reference.h"
#include <iostream>
#include <random>
using namespace opticbook4800;
int main()
{
    std::mt19937_64 rng(42);
    unsigned checked = 0, failures = 0;
    constexpr unsigned outputRows = 48;
    for (unsigned r = 100; r <= 1200; ++r)
        for (auto mode : {MainStartMode::RGB, MainStartMode::GRAY}) {
            auto p = make_scan_plan(calibration_profile(r), mode, r);
            // Reduce height only, keeping densities, widths and the plan invariants.
            const unsigned out = outputRows;
            const unsigned src = static_cast<unsigned>((static_cast<std::uint64_t>(out)*p.y_dpi + p.requested - 1)/p.requested);
            const unsigned extra = static_cast<unsigned>(rng()%3);
            p.source_lines = src + extra;
            p.output_lines = out;
            p.frame.raw_lines = p.source_lines + p.alignment_rows() + static_cast<unsigned>(rng()%3);
            const std::size_t stride = static_cast<std::size_t>(p.frame.width_pixels)*p.frame.bytes_per_pixel;
            p.frame.declared_bytes = static_cast<std::uint32_t>(stride*p.frame.raw_lines);
            std::vector<std::uint8_t> raw(p.frame.declared_bytes);
            for (auto& b : raw) b = static_cast<std::uint8_t>(rng());
            auto whole = raw;
            present_scan_in_place(whole, p);
            ScanPresentation pres(p);
            std::size_t mark = 0; unsigned rows = 0, last = 0;
            while (mark < raw.size()) {
                const std::size_t step = 1 + rng() % (rng()%4 == 0 ? 7 : stride*3);
                mark = std::min(raw.size(), mark + step);
                rows = pres.advance(raw, mark);
                if (rows < last) { ++failures; std::cerr << "rows decreased\n"; }
                last = rows;
            }
            ++checked;
            if (rows != p.output_lines || !std::equal(whole.begin(), whole.end(), raw.begin())) {
                ++failures;
                if (failures < 10) std::cerr << "MISMATCH dpi=" << r << " mode=" << int(mode) << " rows=" << rows << "\n";
            }
        }
    std::cout << "plans checked: " << checked << ", failures: " << failures << "\n";
    return failures != 0 || checked != 2202;
}
