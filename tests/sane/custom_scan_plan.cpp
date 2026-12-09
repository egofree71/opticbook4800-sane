// SPDX-License-Identifier: GPL-2.0-or-later

#include "scan_plan_fixture.h"
#include "opticbook4800_image_modes.h"
#include "frame_reference.h"

#include <chrono>
#include <iostream>
#include <stdexcept>

using namespace opticbook4800;

namespace {
void check(bool ok, const char* message)
{
    if (!ok) throw std::runtime_error(message);
}
void plan_tests()
{
    for (unsigned r = 100; r <= 1200; ++r) {
        for (auto mode : {MainStartMode::RGB, MainStartMode::GRAY}) {
            const auto area = calibration_profile(r);
            const auto p = make_scan_plan(area, mode, r);
            const auto geom = full_platen_geometry(r);
            check(p.output_width == geom.width_px && p.output_lines == geom.height_px,
                  "Presentation dimensions");
            check(p.y_dpi == std::max(r, 300u) && p.x_dpi >= r, "Native densities");
            check(p.source_lines + p.alignment_rows() <= p.frame.raw_lines, "Alignment coverage");
            check(p.bufsel_units % 256 != 0 && p.frame.declared_bytes <= 431245800u,
                  "Transfer envelope");
            check(p.position_steps + 4*p.stepno <= (mode == MainStartMode::RGB ? 706u : 754u),
                  "Compensated origin");
            check(p.direct_steps + 4*p.stepno == (mode == MainStartMode::RGB ? 3100u : 3148u),
                  "Direct position");
        }
    }
    // Independent preset snapshots and byte counts retained from captures.
    for (auto area : {ScanProfile::FULL_PLATEN_100, ScanProfile::FULL_PLATEN_150,
                      ScanProfile::FULL_PLATEN_300, ScanProfile::FULL_PLATEN_600,
                      ScanProfile::FULL_PLATEN_1200})
        for (auto mode : {MainStartMode::RGB, MainStartMode::GRAY}) {
            const auto p = fixture_scan_plan(area, mode);
            check(p.frame.declared_bytes == main_start_frame(mode, area).declared_bytes,
                  "Preset frame changed");
            const auto& common = main_start_common(area, mode);
            const auto& specific = main_start_mode_bytes(mode, area);
            for (std::size_t k=0; k<common.size(); ++k)
                check(p.common[k].value==common[k].value, "Preset common changed");
            for (std::size_t k=0; k<specific.size(); ++k)
                check(p.mode_bytes[k].value==specific[k].value, "Preset mode bytes changed");
            check(p.direct_steps == reference_direct_home_feed(area, mode), "Preset direct feed changed");
        }
    struct Case { unsigned r; MainStartMode mode; unsigned cap, n, pos, raw, maxwd, buf; };
    const Case cases[] = {
        {125, MainStartMode::GRAY, 437, 73, 430, 3511, 8142, 17},
        {400, MainStartMode::RGB, 916, 21, 614, 4697, 3296, 146},
        {450, MainStartMode::RGB, 1031, 18, 626, 5284, 3296, 152},
        // Windows 601 uses 2 extra X columns; preserve Linux fixed 10200.
        {601, MainStartMode::RGB, 5509, 2, 694, 7061, 3934, 269},
        {900, MainStartMode::GRAY, 4125, 2, 742, 10535, 9258, 69},
    };
    for (const auto& c : cases) {
        const auto p = make_scan_plan(calibration_profile(c.r), c.mode, c.r);
        check(p.cap==c.cap && p.stepno==c.n && p.position_steps==c.pos &&
              p.frame.raw_lines==c.raw && p.maxwd==c.maxwd && p.bufsel_units==c.buf,
              "USB custom reference mismatch");
    }
    for (unsigned r : {99u,1201u}) {
        bool refused = false;
        try { (void)calibration_profile(r); } catch (const std::invalid_argument&) { refused=true; }
        check(refused, "Out of range plan accepted");
    }
}

void image_tests()
{
    // Separable rational oracle using explicit interval intersections, not
    // the production first/last span optimization.
    for (auto a : {150u,300u,600u,1200u}) {
        for (auto r : {101u,125u,150u,200u,301u,450u,601u,900u,1200u}) {
            if (r > a) continue;
            const unsigned w=11, h=13, ch=3, ow=w*r/a, oh=h*r/a;
            if (!ow || !oh) continue;
            std::vector<std::uint8_t> p(w*h*ch);
            for (unsigned i=0;i<p.size();++i) p[i]=static_cast<std::uint8_t>(i*19u+i/7u);
            std::vector<std::uint8_t> vertical(w*oh*ch), expected(ow*oh*ch);
            const auto overlap=[](unsigned o,unsigned s,unsigned a,unsigned r) {
                const auto lo=std::max(o*a,s*r), hi=std::min((o+1)*a,(s+1)*r);
                return hi>lo ? hi-lo : 0u;
            };
            for (unsigned y=0;y<oh;++y)
                for (unsigned x=0;x<w*ch;++x) {
                    unsigned sum=0;
                    for (unsigned j=0;j<h;++j) sum+=p[j*w*ch+x]*overlap(y,j,a,r);
                    vertical[y*w*ch+x]=static_cast<std::uint8_t>(sum/a);
                }
            for (unsigned y=0;y<oh;++y)
                for (unsigned x=0;x<ow;++x)
                    for (unsigned c=0;c<ch;++c) {
                        unsigned sum=0;
                        for (unsigned j=0;j<w;++j)
                            sum+=vertical[(y*w+j)*ch+c]*overlap(x,j,a,r);
                        expected[(y*ow+x)*ch+c]=static_cast<std::uint8_t>(sum/a);
                    }
            reduce_area_in_place(p,w,h,ch,a,a,r,ow,oh);
            check(p==expected,"Weighted interval oracle");
        }
    }
    // A small native staggered gray frame: odd columns observed four lines
    // later; native presentation must keep the samples rather than blur.
    auto p=make_scan_plan(ScanProfile::FULL_PLATEN_1200,MainStartMode::GRAY,1200);
    p.frame={4,7,1,28};p.source_lines=2;p.output_width=4;p.output_lines=2;
    std::vector<std::uint8_t> raw(28);
    for (unsigned y=0;y<7;++y) for(unsigned x=0;x<4;++x)raw[y*4+x]=10*y+x;
    present_scan_in_place(raw,p);
    check(raw==std::vector<std::uint8_t>({0,41,2,43,10,51,12,53}),"Native CCD registration");

    // Hand-computed 601 RGB fixture, two output rows and two raw columns.
    // Alternating row intensities make the 0.02/0.04/0.0033-row fractions visible.
    // Even/odd aligned RGB at y=0: (20,28,37)/(30,38,46);
    // at y=1: (220,211,202)/(209,201,193). The sliding mean gives
    // (25,33,41) or (214,206,197) at x=0, keeping x=1 unchanged.
    // Integrating the 601:599 horizontal overlaps, then flooring, gives
    // the six literal values below (no production-derived expected value).
    p = make_scan_plan(ScanProfile::FULL_PLATEN_1200, MainStartMode::RGB, 601);
    p.frame = {2, 29, 3, 174};
    p.source_lines = 2; p.output_width = 1; p.output_lines = 2;
    raw.resize(174);
    for (unsigned y = 0; y < 29; ++y)
        for (unsigned x = 0; x < 2; ++x)
            for (unsigned c = 0; c < 3; ++c)
                raw[(y*2+x)*3+c] = static_cast<std::uint8_t>(
                    y % 2 ? 220 - 10*x - 5*c : 20 + 10*x + 5*c);
    present_scan_in_place(raw, p);
    check(raw == std::vector<std::uint8_t>({27,35,43,211,203,195}),
          "Fractional RGB and parity registration (manual oracle)");
}
}

int main(int argc, char**)
{
    try {
        plan_tests();
        image_tests();
        if (argc>1) {
            for (unsigned r : {100u,200u,300u,400u,600u,601u,900u,1200u}) {
                auto p=make_scan_plan(calibration_profile(r),MainStartMode::RGB,r);
                std::vector<std::uint8_t> raw(static_cast<std::size_t>(p.frame.declared_bytes));
                for (std::size_t i=0;i<raw.size();++i)raw[i]=static_cast<std::uint8_t>(i*7+i/2048);
                const auto start=std::chrono::steady_clock::now();
                present_scan_in_place(raw,p);
                const auto elapsed=std::chrono::duration<double>(std::chrono::steady_clock::now()-start);
                std::cout<<r<<" dpi: "<<elapsed.count()<<" s, "<<raw.capacity()<<" byte capacity\n";
            }
        }
        std::cout<<"CUSTOM_SCAN_PLAN_OK\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr<<e.what()<<'\n';
        return 1;
    }
}
