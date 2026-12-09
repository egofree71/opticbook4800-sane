// SPDX-License-Identifier: GPL-2.0-or-later

/** @file @brief Partial-platen geometry, shading and synthetic transport regression. */
#include "gl845_scan_sim.h"
#include "frame_reference.h"
#include "../../sane/backend/opticbook4800/opticbook4800_image_modes.h"
#include "../../sane/backend/opticbook4800/opticbook4800_sane_geometry.h"
#include "../../sane/backend/opticbook4800/opticbook4800_adaptive_threshold.h"
#include "../../sane/backend/opticbook4800/opticbook4800_afe_feedback.h"
#include "../../sane/backend/opticbook4800/opticbook4800_scan_pipeline.h"

#include <iostream>

using namespace gl845sim;

namespace {
void plan_checks()
{
    check(split_motor_feed(25574,4).reg6a==255 && split_motor_feed(25574,4).feedl==23534 &&
          split_motor_feed(27984,4).reg6a==255 && split_motor_feed(27984,4).feedl==25944,
          "W1a/W1b motor split");
    for(unsigned steps : {0u,8u,2040u,32001u}) {
        bool rejected=false;
        try { split_motor_feed(steps,4); } catch(const std::invalid_argument&) { rejected=true; }
        check(rejected,"Invalid feed accepted");
    }
    // Observed main dimensions and SDRAM fields from W1a/W1b, W2, W3.
    // The Linux Y shift uses the modeled motor pitch, not the nominal
    // vendor position; calibration stays full width even for W3.
    struct Observed { PixelRect rect; unsigned width, lines, maxwd, bufsel, windows_delta, model_delta; };
    const Observed windows[] = {
        {{0,3147,2550,3502},2550,368,2977,0x64,25176,28},
        {{0,8,2550,158},2550,163,2977,0x64,64,0},
        {{1246,1483,1396,1633},150,163,2677,0x06,11864,13},
    };
    const auto full300=make_scan_plan(ScanProfile::FULL_PLATEN_300,MainStartMode::RGB,300);
    for(const auto& w : windows) {
        const auto p=make_scan_plan(ScanProfile::FULL_PLATEN_300,MainStartMode::RGB,300,w.rect);
        check(p.frame.width_pixels==w.width && p.frame.raw_lines==w.lines &&
              p.maxwd==w.maxwd && p.bufsel_units==w.bufsel,"Windows main-window oracle");
        // Independent observed Windows deltas, with the predicted motor-pitch
        // correction for the nominal row origin (not Windows' bright ramp).
        check(p.position_steps-full300.position_steps==w.windows_delta+w.model_delta &&
              p.direct_steps-full300.direct_steps==w.windows_delta+w.model_delta,
              "Windows displacement oracle");
    }
    // Entire problematic native Speed1 band, including an acquisition at
    // the right hardware edge which must grow to the left instead.
    for(unsigned width=5197;width<=5216;++width) {
        for(unsigned x : {0u,10200u-width}) {
            const auto p=make_scan_plan(ScanProfile::FULL_PLATEN_1200,MainStartMode::RGB,1200,
                                        {x,200,x+width,801});
            check(p.frame.width_pixels==5218 && p.bufsel_units%256!=0 &&
                  p.raw_x0<=x && p.raw_x0+p.frame.width_pixels>=x+width,
                  "Speed1 BUFSEL window expansion");
        }
    }
    // Real 300-dpi incidents near HOME, plus the same width at the right edge.
    // Output coordinates remain exact, including odd widths and odd origins.
    for (const auto& r : {PixelRect(415,0,2204,2439),
                          PixelRect(508,0,2283,2434),
                          PixelRect(775,0,2550,2434)}) {
        const auto p=make_scan_plan(ScanProfile::FULL_PLATEN_300,MainStartMode::RGB,300,r);
        check(p.frame.width_pixels==r.width()+1 && p.output_width==r.width() &&
              p.raw_x0==(r.x1==2550 ? r.x0-1 : r.x0) &&
              p.frame.raw_lines==r.height()+13 && p.raw_y0==0 &&
              p.position_steps==full300.position_steps && p.direct_steps==full300.direct_steps,
              "Physical odd-width regression");
    }
    unsigned zero_candidates=0;
    unsigned count = 0, long_feeds = 0, widened = 0;
    for (unsigned dpi = 100; dpi <= 1200; ++dpi) {
        for (auto mode : {MainStartMode::RGB, MainStartMode::GRAY}) {
            const auto area = calibration_profile(dpi);
            const auto full = make_scan_plan(area, mode, dpi);
            // Exhaust the vertical origin domain, including raw rows not
            // reachable at a particular presentation density. Establish
            // the upper/lower bounds of the shared predicate independently
            // of make_scan_plan's partial-position correction.
            for (unsigned y = 0; y <= full.source_lines; ++y) {
                const auto position = full.position_steps +
                    std::uint64_t(y)*full.line_period*(full.line_selector+1)/full.cap;
                check(position > 0 && position <= 32000, "Position predicate domain");
                check(!motor_feed_encodable(position) ==
                    (position <= 2040 && position % 8 == 0), "FEEDL predicate equivalence");
            }
            const unsigned w = full.output_width, h = full.output_lines, m = (dpi+1)/2;
            const PixelRect rectangles[] = {
                {0,0,w,h}, {0,0,m,m}, {1,1,m+1,m+1},
                {w-m,h-m,w,h}, {w/2,h/2,w/2+m,h/2+m},
                {0,h-m,w,h}, {w-m,0,w,m}, {0,1,w,h-1},
                {w/4,h/4,w*3/4,h*3/4}, {0,0,w,h/2},
                {0,0,w/2,h}, {w/2,0,w,h},
                {0,0,std::max(m,5197u*dpi/1200),m},
                {0,0,std::max(m,5216u*dpi/1200),m},
            };
            for (const auto& r : rectangles) {
                const auto p = make_scan_plan(area, mode, dpi, r);
                check(p.output_x0 == r.x0 && p.output_y0 == r.y0 &&
                      p.output_width == r.width() && p.output_lines == r.height(),
                      "Presentation extent");
                check(p.raw_x0 + p.frame.width_pixels <= full.frame.width_pixels &&
                      p.raw_y0 + p.frame.raw_lines <= full.frame.raw_lines &&
                      p.frame.declared_bytes <= full.frame.declared_bytes &&
                      p.frame.declared_bytes == std::uint64_t(p.frame.width_pixels) *
                          p.frame.raw_lines * p.frame.bytes_per_pixel,
                      "Acquisition envelope");
                check(p.source_lines + p.alignment_rows() <= p.frame.raw_lines &&
                      std::uint64_t(p.raw_x0)*dpi <= std::uint64_t(r.x0)*p.x_dpi &&
                      std::uint64_t(p.raw_x0+p.frame.width_pixels)*dpi >= std::uint64_t(r.x1)*p.x_dpi &&
                      std::uint64_t(p.raw_y0)*dpi <= std::uint64_t(r.y0)*p.y_dpi &&
                      std::uint64_t(p.raw_y0+p.source_lines)*dpi >= std::uint64_t(r.y1)*p.y_dpi,
                      "Raw coverage");
                const auto delta = p.position_steps-full.position_steps;
                const auto rate = p.line_period*(p.line_selector+1);
                const auto ceil_steps = [&](unsigned n) {
                    return (std::uint64_t(n)*rate+p.cap-1)/p.cap;
                };
                check(p.position_steps >= full.position_steps &&
                      delta == p.direct_steps-full.direct_steps &&
                      delta+ceil_steps(p.frame.raw_lines) <= ceil_steps(full.frame.raw_lines),
                      "Modeled endpoint");
                for (const auto steps : {p.direct_steps, p.position_steps}) {
                    const auto f = split_motor_feed(steps, 4);
                    check(f.feedl && f.feedl+8u*f.reg6a == steps &&
                          f.reg6a == std::min(255u,steps/8), "Feed encoding");
                }
                check(p.frame.width_pixels%2u == 0 &&
                      (p.bufsel_units&255u) != 0 && p.maxwd <= full.maxwd,
                      "SDRAM bounds");
                const unsigned deletion = (full.window.end_pixel-full.window.start_pixel)/
                                          full.frame.width_pixels;
                check(p.window.start_pixel == full.window.start_pixel+deletion*p.raw_x0 &&
                      p.window.end_pixel == p.window.start_pixel+deletion*p.frame.width_pixels,
                      "Deletion phase");
                if (p.direct_steps > 16800) ++long_feeds;
                const unsigned expected_top = std::uint64_t(r.y0)*p.y_dpi/dpi;
                const unsigned expected_bottom = r.y0==0 && r.y1==h ? full.source_lines :
                    (std::uint64_t(r.y1)*p.y_dpi+dpi-1)/dpi;
                check(p.raw_y0==expected_top && p.source_lines==expected_bottom-expected_top,
                      "Unexpected full-height fallback");
                if (p.staggered() && p.frame.width_pixels <
                    full.frame.width_pixels && p.frame.width_pixels >
                    (std::uint64_t(r.x1)*p.x_dpi+dpi-1)/dpi -
                    (std::uint64_t(r.x0)*p.x_dpi/dpi) + 1) ++widened;
                if (r.width()==w && r.height()==h)
                    check(p.frame.declared_bytes==full.frame.declared_bytes &&
                          p.position_steps==full.position_steps &&
                          p.direct_steps==full.direct_steps && p.bufsel_units==full.bufsel_units,
                          "Full-page plan changed");
                ++count;
            }
            for (const auto& r : {PixelRect(0,0,m/2,m), PixelRect(0,0,m,h+1), PixelRect()}) {
                bool rejected = false;
                try { make_scan_plan(area, mode, dpi, r); }
                catch (const std::invalid_argument&) { rejected = true; }
                check(rejected, "Invalid rectangle not rejected");
            }
            // Exercise zero-FEEDL candidates using the floored displacement.
            // Coverage alone cannot distinguish a silent full-height fallback.
            for(unsigned y=1;y<std::min(200u,h-m);++y) {
                const unsigned source_y=y*full.y_dpi/dpi;
                const unsigned delta=source_y*full.line_period*(full.line_selector+1)/full.cap;
                if(full.position_steps+delta<=2040 && (full.position_steps+delta)%8==0) {
                    const auto p=make_scan_plan(area,mode,dpi,{0,y,m,y+m});
                    check(p.raw_y0==source_y && p.source_lines<full.source_lines &&
                          p.position_steps==full.position_steps+delta-1 &&
                          motor_feed_encodable(p.position_steps), "Zero-FEEDL adjustment");
                    ++zero_candidates;
                    break;
                }
            }
        }
    }
    // Sweep every bottom-reaching origin in the two custom profiles where
    // the independent review found frequent endpoint-rounding fallbacks.
    for (const auto dpi : {301u,601u}) {
        const auto mode = dpi==301 ? MainStartMode::GRAY : MainStartMode::RGB;
        const auto area = calibration_profile(dpi);
        const auto full = make_scan_plan(area,mode,dpi);
        for (unsigned y=1; y+(dpi+1)/2<=full.output_lines; ++y) {
            const auto p=make_scan_plan(area,mode,dpi,{0,y,full.output_width,full.output_lines});
            const auto raw_top=std::uint64_t(y)*full.y_dpi/dpi;
            check(p.raw_y0==raw_top && (raw_top==0 || p.source_lines<full.source_lines),
                  "Bottom-reaching crop lost vertical optimization");
        }
    }
    check(long_feeds && widened, "No exercise of long feed or BUFSEL expansion");
    check(zero_candidates>0,"No zero-FEEDL candidate exercised");
    std::cout << "partial plans: " << count << ", long feeds: " << long_feeds
              << ", width expansions: " << widened
              << ", zero-FEEDL profiles: " << zero_candidates << '\n';
}

std::vector<std::uint8_t> raw_frame(const ScanPlan& p, unsigned full_width)
{
    std::vector<std::uint8_t> raw(p.frame.declared_bytes);
    const auto ch = p.frame.bytes_per_pixel;
    const auto stride = p.frame.width_pixels*ch;
    for (unsigned y = 0; y < p.frame.raw_lines; ++y) {
        const auto start = ((y+p.raw_y0)*full_width+p.raw_x0)*ch;
        for (unsigned x = 0; x < stride; ++x)
            raw[y*stride+x] = Gl845Sim::image_byte(start+x);
    }
    return raw;
}

std::vector<std::uint8_t> adapt(const std::vector<std::uint8_t>& gray, const PixelRect& r, unsigned dpi)
{
    AdaptiveThreshold a(r.width(),r.height(),dpi);
    const auto stride = (r.width()+7)/8;
    std::vector<std::uint8_t> out(stride*r.height());
    for (unsigned y = 0; y < r.height(); ++y)
        a.push(gray.data()+y*r.width(),out.data()+a.rows_written()*stride);
    while (a.rows_written() < r.height())
        a.finish_row(out.data()+a.rows_written()*stride);
    return out;
}

void image_checks()
{
    for (unsigned dpi : {100u,149u,150u,200u,300u,301u,600u,601u,900u,1200u}) {
        for (auto mode : {MainStartMode::RGB,MainStartMode::GRAY}) {
            const auto area = calibration_profile(dpi);
            const auto full = make_scan_plan(area,mode,dpi);
            const unsigned m = (dpi+1)/2;
            // Render the whole width and height, including the bottom and
            // the last smoothing neighbor. Absolute raw samples are identical
            // across both acquisitions, regardless of the selected window.
            auto page = raw_frame(full,full.frame.width_pixels);
            present_scan_in_place(page,full);
            for (const auto& rect : {PixelRect(1,3,m+2,m+4),
                    PixelRect(full.output_width-m-1,full.output_lines-m,
                              full.output_width,full.output_lines),
                    PixelRect(full.output_width/2+1,full.output_lines/2+1,
                              full.output_width/2+m+2,full.output_lines/2+m+2)}) {
                const auto part = make_scan_plan(area,mode,dpi,rect);
                auto raw = raw_frame(part,full.frame.width_pixels);
                ScanPresentation presenter(part);
                for (std::size_t n=0; n<raw.size(); n+=65537)
                    presenter.advance(raw,n);
                check(presenter.advance(raw,raw.size())==rect.height(),"Missing partial rows");
                const auto ch = full.frame.bytes_per_pixel;
                const auto stride = rect.width()*ch;
                raw.resize(stride*rect.height());
                std::vector<std::uint8_t> expected(raw.size());
                for (unsigned y=0;y<rect.height();++y)
                    std::copy_n(page.data()+((rect.y0+y)*full.output_width+rect.x0)*ch,
                                stride,expected.data()+y*stride);
                check(raw==expected,"Partial presentation differs from full crop");
                if (mode==MainStartMode::GRAY) {
                    check(render_black_white(raw,rect.width(),rect.height(),129)==
                          render_black_white(expected,rect.width(),rect.height(),129),"Manual B&W");
                    check(adapt(raw,rect,dpi)==adapt(expected,rect,dpi),"Adaptive B&W");
                }
            }
        }
    }
    std::cout << "Partial images: 60 full-crop comparisons passed\n";
}

void shading_checks()
{
    for (unsigned full_width : {850u,1276u,2550u,5100u,10200u}) {
        ShadingUpload full;
        full.logical_bytes = shading_logical_size(full_width);
        full.bulk_bytes.resize(shading_padded_size(full_width),0);
        for (unsigned i=0;i<full.logical_bytes;++i) full.bulk_bytes[i]=Gl845Sim::image_byte(i);
        check(crop_shading_upload(full,full_width,0,full_width).bulk_bytes==full.bulk_bytes,
              "Full shading must remain identical");
        bool rejected=false;
        try { crop_shading_upload(full,full_width,full_width-1,2); }
        catch(const std::invalid_argument&) { rejected=true; }
        check(rejected,"Out-of-bounds shading accepted");
        for (unsigned width : {42u,43u,150u,full_width-1}) {
            const unsigned left = full_width-width;
            const auto cropped=crop_shading_upload(full,full_width,left,width);
            check(cropped.logical_bytes==shading_logical_size(width) &&
                  cropped.bulk_bytes.size()==shading_padded_size(width),"Shading lengths");
            unsigned source=0;
            for(unsigned i=0;i<left*3;++i) { ++source; if(source%128==126) source+=2; }
            unsigned ordinary=0;
            for (unsigned i=0;i<cropped.logical_bytes/4;++i) {
                if (i%128>=126) {
                    for(unsigned c=0;c<4;++c) check(cropped.bulk_bytes[i*4+c]==0,"Shading gap");
                } else {
                    for(unsigned c=0;c<4;++c)
                        check(cropped.bulk_bytes[i*4+c]==full.bulk_bytes[source*4+c],"Shading coefficient");
                    ++source; if(source%128==126) source+=2;
                    ++ordinary;
                }
            }
            check(ordinary==width*3,"Shading record count");
            for(unsigned i=cropped.logical_bytes;i<cropped.bulk_bytes.size();++i)
                check(cropped.bulk_bytes[i]==0,"Shading padding");
        }
    }
}

struct Collect final : RawImageOutput {
    std::vector<std::uint8_t> bytes;
    bool write(const std::uint8_t* data,std::size_t size) override {
        bytes.insert(bytes.end(),data,data+size); return true;
    }
};

void transport_checks()
{
    for (unsigned dpi : {100u,300u,301u,600u,601u,900u,1200u}) {
        for (auto mode : {MainStartMode::RGB, MainStartMode::GRAY}) {
            const auto area = calibration_profile(dpi);
            const auto full = make_scan_plan(area,mode,dpi);
            const unsigned m=(dpi+1)/2;
            const auto p=make_scan_plan(area,mode,dpi,{full.output_width-m-1,full.output_lines-m,
                                                       full.output_width,full.output_lines});
            Gl845Sim sim;
            sim.absolute_image=true;
            MemoryJournal journal;
            Collect output;
            BoundedScanUsbPort port(sim,journal,p);
            ScanSetup setup(port,port,session_profile(area));
            RgbAfeFeedback feedback(area);
            ScanOwner owner(port,setup,feedback,p);
            ScanPipeline pipeline(owner,port,output,p);
            const auto result=pipeline.run(mode);
            check(result.disposition==ScanDisposition::COMPLETE && !port.failed() &&
                  sim.hazards.empty() && sim.position==0 && journal.has("SCAN_RESTED"),
                  "Partial scanner path did not complete");
            check(output.bytes==raw_frame(p,full.frame.width_pixels),"Staged window/raw geometry");
            unsigned uploads=0;
            for (const auto& u:sim.uploads) if(u.address==kShadingAddress) {
                const auto w=uploads++==0?full.frame.width_pixels:p.frame.width_pixels;
                check(u.logical_bytes==shading_logical_size(w),"Stage shading extent");
            }
            check(uploads==2,"Missing partial shading uploads");
            const auto table=owner.take_calibration_table();
            check(table.logical_bytes==shading_logical_size(full.frame.width_pixels),
                  "Cached table must stay full width");
        }
    }
    // Cancellation raised during the long positioning feed. The existing
    // path must finish the feed, start normally, then cancel/rest or finish
    // normally if the final packet was already reached.
    const auto p=make_scan_plan(ScanProfile::FULL_PLATEN_300,MainStartMode::RGB,300,
                                {100,3100,500,3300});
    for (unsigned fault=0;fault<4;++fault) {
        Gl845Sim sim;
        sim.absolute_image=true;
        MemoryJournal journal;
        Collect output;
        std::atomic<bool> cancel{false};
        if (fault<2) { sim.request_cancel=&cancel; sim.cancel_during_positioning=fault==0; }
        else if(fault==2) sim.first_main_bulk_fault=-7;
        else sim.stall_positioning=true;
        BoundedScanUsbPort port(sim,journal,p);
        ScanSetup setup(port,port,session_profile(p.area));
        RgbAfeFeedback feedback(p.area);
        ScanOwner owner(port,setup,feedback,p);
        ScanPipeline pipe(owner,port,output,p,&cancel);
        const auto result=pipe.run(p.mode);
        check(fault<2 ? result.disposition==ScanDisposition::CANCELLED_RESTED &&
                        sim.position==0 && journal.has("CANCEL_RESTED")
                      : result.disposition==ScanDisposition::RECOVERY_REQUIRED &&
                        !journal.has("SCAN_RESTED"),"Partial cancellation/fault result");
        check(sim.hazards.empty(),"Partial cancellation/fault hazards");
        if(fault==3) check(!journal.has("MAIN_SCAN_SENT"),"Main scan triggered after positioning timeout");
    }
}
}

int main()
{
    try {
        plan_checks(); image_checks(); shading_checks(); transport_checks();
        std::cout << "PARTIAL_SCAN_OK\n";
        return 0;
    } catch(const std::exception& e) {
        std::cerr << e.what() << '\n'; return 1;
    }
}
