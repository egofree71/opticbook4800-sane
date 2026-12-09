// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Full-platen multiresolution regression through the exported SANE API.
 *
 * Linked only to the synthetic GL845 backend and failing libusb stubs.
 * Checks the exact SANE frame geometry, sampled pixels, mode transitions,
 * cancellation, and durable failure states without any physical USB I/O.
 */
#include <sane/sane.h>
#include "scanner_log_events.h"
#include "opticbook4800_sim_acquirer.h"
#include "../../sane/backend/opticbook4800/opticbook4800_standby.h"
#include <sane/saneopts.h>
#include <chrono>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>
#include <sys/select.h>

extern "C" {
SANE_Status sane_opticbook4800_init(SANE_Int*, SANE_Auth_Callback);
void sane_opticbook4800_exit();
SANE_Status sane_opticbook4800_open(SANE_String_Const, SANE_Handle*);
const SANE_Option_Descriptor* sane_opticbook4800_get_option_descriptor(SANE_Handle, SANE_Int);
SANE_Status sane_opticbook4800_control_option(SANE_Handle, SANE_Int, SANE_Action,
                                             void*, SANE_Int*);
SANE_Status sane_opticbook4800_get_parameters(SANE_Handle, SANE_Parameters*);
SANE_Status sane_opticbook4800_start(SANE_Handle);
SANE_Status sane_opticbook4800_read(SANE_Handle, SANE_Byte*, SANE_Int, SANE_Int*);
SANE_Status sane_opticbook4800_set_io_mode(SANE_Handle, SANE_Bool);
SANE_Status sane_opticbook4800_get_select_fd(SANE_Handle, SANE_Int*);
void sane_opticbook4800_cancel(SANE_Handle);
void sane_opticbook4800_close(SANE_Handle);
}

namespace {
void check(bool ok, const char* message)
{
    if (!ok) throw std::runtime_error(message);
}

/** Session events recorded in scanner.log, one per line. */
std::string contents(const std::string& path)
{
    return scanner_log::session_events(path);
}

SANE_Int option(SANE_Handle h, const char* name)
{
    for (SANE_Int i = 1; ; ++i) {
        const auto* d = sane_opticbook4800_get_option_descriptor(h, i);
        if (!d) throw std::runtime_error("Missing SANE option");
        if (d->name && std::strcmp(d->name, name) == 0) return i;
    }
}

void set_word(SANE_Handle h, const char* name, SANE_Word value)
{
    check(sane_opticbook4800_control_option(h, option(h, name), SANE_ACTION_SET_VALUE,
                                           &value, nullptr) == SANE_STATUS_GOOD,
          "SANE word option failed");
}

SANE_Word get_word(SANE_Handle h, const char* name)
{
    SANE_Word value = -1;
    check(sane_opticbook4800_control_option(h, option(h, name), SANE_ACTION_GET_VALUE,
        &value, nullptr) == SANE_STATUS_GOOD, "SANE word read failed");
    return value;
}

SANE_Status set_standby(SANE_Handle h, bool armed)
{
    return sane_opticbook4800_control_option(h, option(h, armed ? "standby-arm" : "standby-disarm"),
                                             SANE_ACTION_SET_VALUE, nullptr, nullptr);
}

void wait_idle(SANE_Handle h)
{
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
    while (get_word(h, "scan-busy")) {
        check(std::chrono::steady_clock::now() < deadline, "worker release timeout");
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
}

std::uint64_t resident_kib()
{
    std::ifstream file("/proc/self/status");
    std::string line;
    while (std::getline(file, line)) {
        if (line.compare(0, 6, "VmRSS:") != 0) continue;
        std::istringstream fields(line.substr(6));
        std::uint64_t value = 0;
        if (fields >> value) return value;
    }
    throw std::runtime_error("Cannot read process RSS");
}

void set_mode(SANE_Handle h, const char* mode)
{
    char value[64]{};
    std::strncpy(value, mode, sizeof value - 1);
    check(sane_opticbook4800_control_option(h, option(h, SANE_NAME_SCAN_MODE),
                                           SANE_ACTION_SET_VALUE, value, nullptr) ==
          SANE_STATUS_GOOD, "SANE mode failed");
}

void full_area(SANE_Handle h)
{
    set_word(h, SANE_NAME_SCAN_TL_X, 0);
    set_word(h, SANE_NAME_SCAN_TL_Y, 0);
    for (const auto* name : {SANE_NAME_SCAN_BR_X, SANE_NAME_SCAN_BR_Y}) {
        const auto* d = sane_opticbook4800_get_option_descriptor(h, option(h, name));
        set_word(h, name, d->constraint.range->max);
    }
}

// Independent synthetic pixel oracle; no backend geometry helper is used.
unsigned raw(std::uint64_t offset)
{
    return static_cast<unsigned>((offset * 7 + (offset >> 11)) & 255);
}

// Independent oracle for the two reduced resolutions: integer row reduction
// precedes the column reduction at 200 dpi. See IMAGE_PIPELINE.md.
unsigned source_pixel(unsigned x, unsigned y, unsigned channel, bool gray, unsigned width)
{
    return gray ? raw(std::uint64_t(y) * width + x) :
        raw((std::uint64_t(y + 6 * channel) * width + x) * 3 + channel);
}

unsigned reduced_pixel(unsigned x, unsigned y, unsigned channel, bool gray, unsigned dpi)
{
    const auto source = [&](unsigned sx, unsigned sy) {
        return source_pixel(sx, sy, channel, gray, dpi == 100 ? 850 : 2550);
    };
    if (dpi == 100)
        return (source(x, 3 * y) + source(x, 3 * y + 1) + source(x, 3 * y + 2)) / 3;
    const auto reduce = [](unsigned a, unsigned b, unsigned c, unsigned phase) {
        return phase == 0 ? (2 * a + b) / 3 : (b + 2 * c) / 3;
    };
    const auto gx = 3 * (x / 2), gy = 3 * (y / 2);
    unsigned columns[3];
    for (unsigned i = 0; i < 3; ++i)
        columns[i] = reduce(source(gx + i, gy), source(gx + i, gy + 1),
                            source(gx + i, gy + 2), y % 2);
    return reduce(columns[0], columns[1], columns[2], x % 2);
}

// Independent per-pixel oracle; integrate overlap over each axis, and
// sample the nominal CCD position at each parity before host reduction.
unsigned custom_pixel(unsigned x, unsigned y, unsigned c, bool gray, unsigned dpi)
{
    const unsigned xd = dpi == 100 ? 100 : dpi <= 150 ? 150 :
                       dpi <= 300 ? 300 : dpi <= 600 ? 600 : 1200;
    const unsigned yd = std::max(dpi,300u);
    const unsigned width = xd == 150 ? 1276 : xd*17/2;
    const unsigned channels = gray ? 1 : 3;
    const auto aligned = [&](unsigned sx,unsigned sy) {
        // Evaluate the piecewise-linear signal as a signed increment from
        // its lower sample. Floor negative increments explicitly (C++ integer
        // division truncates toward zero). The small 601 fixture independently
        // checks the fractional/parity values by hand.
        const unsigned position = 1200u*sy + 24u*c*yd + (xd==1200 ? 4u*(sx%2)*yd : 0u);
        const auto off=(std::uint64_t(position/1200)*width+sx)*channels+c;
        const auto f = static_cast<int>(position%1200);
        const int a = raw(off);
        if (f == 0) return static_cast<unsigned>(a);
        const int increment = (static_cast<int>(raw(off+width*channels))-a)*f;
        const int floor_increment = (increment < 0 ? increment-1199 : increment)/1200;
        return static_cast<unsigned>(a+floor_increment);
    };
    const auto sample = [&](unsigned sx,unsigned sy) {
        const auto a=aligned(sx,sy);
        return xd==1200 && dpi<1200 && sx+1<width ? (a+aligned(sx+1,sy))/2 : a;
    };
    unsigned sumx=0;
    for (unsigned sx=x*xd/dpi;sx*dpi<(x+1)*xd;++sx) {
        const unsigned wx=std::min((x+1)*xd,(sx+1)*dpi)-std::max(x*xd,sx*dpi);
        unsigned sumy=0;
        for (unsigned sy=y*yd/dpi;sy*dpi<(y+1)*yd;++sy) {
            const unsigned wy=std::min((y+1)*yd,(sy+1)*dpi)-std::max(y*yd,sy*dpi);
            sumy+=sample(sx,sy)*wy;
        }
        sumx+=sumy/yd*wx;
    }
    return sumx/xd;
}

unsigned output_byte(std::uint64_t offset, unsigned width, unsigned bpl,
                     unsigned x0, unsigned y0, unsigned full_width, unsigned dpi,
                     const std::string& mode)
{
    const auto y = offset / bpl + y0;
    const auto xbyte = offset % bpl;
    const auto pixel = [&](unsigned x, unsigned c, bool gray) {
        if (dpi == 100 || dpi == 200)
            return reduced_pixel(x, static_cast<unsigned>(y), c, gray, dpi);
        if (dpi == 300 || dpi == 600)
            return gray ? raw(y * full_width + x) :
                raw(((y + dpi / 50 * c) * full_width + x) * 3 + c);
        return custom_pixel(x, static_cast<unsigned>(y), c, gray, dpi);
    };
    if (mode == "Color") {
        const auto c = xbyte % 3;
        const auto x = xbyte / 3 + x0;
        return pixel(x, c, false);
    }
    if (mode == "Gray") return pixel(xbyte + x0, 0, true);
    unsigned packed = 0;
    for (unsigned bit = 0; bit < 8 && xbyte * 8 + bit < width; ++bit)
        if (pixel(xbyte * 8 + x0 + bit, 0, true) < 129)
            packed |= 0x80u >> bit;
    return packed;
}

void scan(SANE_Handle h, unsigned dpi, const std::string& mode,
          unsigned width, unsigned height, unsigned x0 = 0, unsigned y0 = 0)
{
    set_word(h, SANE_NAME_SCAN_RESOLUTION, dpi);
    set_mode(h, mode.c_str());
    SANE_Parameters p{};
    check(sane_opticbook4800_get_parameters(h, &p) == SANE_STATUS_GOOD, "parameters");
    const unsigned bpl = mode == "Color" ? width * 3 :
                         mode == "Gray" ? width : (width + 7) / 8;
    check(p.pixels_per_line == static_cast<int>(width) && p.lines == static_cast<int>(height) &&
          p.bytes_per_line == static_cast<int>(bpl) &&
          p.depth == (mode == "Lineart" ? 1 : 8) &&
          p.format == (mode == "Color" ? SANE_FRAME_RGB : SANE_FRAME_GRAY),
          "Incorrect advertised full-platen frame");
    check(sane_opticbook4800_start(h) == SANE_STATUS_GOOD, "worker start");
    const std::uint64_t expected = std::uint64_t(bpl) * height;
    const unsigned full_width = dpi == 1200 ? 10200 : dpi == 600 ? 5100 : 2550;
    std::uint64_t seen = 0;
    SANE_Byte buffer[65536];
    SANE_Int got = 0;
    SANE_Status status;
    while ((status = sane_opticbook4800_read(h, buffer, sizeof buffer, &got)) == SANE_STATUS_GOOD) {
        check(got > 0 && seen + got <= expected, "frame transfer length");
        // Every chunk's first and last byte, including the last page row.
        for (const int i : {0, got - 1})
            check(buffer[i] == output_byte(seen + i, width, bpl, x0, y0,
                                            full_width, dpi, mode), "synthetic pixel differs");
        seen += got;
    }
    check(status == SANE_STATUS_EOF && seen == expected && got == 0, "wrong frame length");
    sane_opticbook4800_cancel(h);
}

void wait_event(const std::string& path, const char* event)
{
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
    while (contents(path).find(std::string(event) + "\n") == std::string::npos) {
        check(std::chrono::steady_clock::now() < deadline, "journal wait expired");
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

// Direct 300-dpi Sauvola oracle on the small test crop (not the platen).
unsigned adaptive_byte(unsigned offset, unsigned width, unsigned height)
{
    const unsigned stride = (width+7)/8;
    const unsigned y = offset/stride, start = (offset%stride)*8;
    unsigned packed = 0;
    for (unsigned bit = 0; bit < 8 && start+bit < width; ++bit) {
        const unsigned x = start+bit;
        const unsigned g = raw(std::uint64_t(y)*2550+x);
        double sum = 0, square = 0;
        for (int dy = -17; dy <= 17; ++dy) {
            const int yy = std::max(0, std::min(static_cast<int>(height)-1, static_cast<int>(y)+dy));
            for (int dx = -17; dx <= 17; ++dx) {
                const int xx = std::max(0, std::min(static_cast<int>(width)-1, static_cast<int>(x)+dx));
                const double v = raw(std::uint64_t(yy)*2550+xx);
                sum += v;
                square += v*v;
            }
        }
        const double mean = sum/1225;
        const double limit = mean*(1+.20*(std::sqrt(std::max(0.0,square/1225-mean*mean))/128-1));
        if (g <= 53 || g <= limit) packed |= 0x80u >> bit;
    }
    return packed;
}

void adaptive_progressive(SANE_Handle h, const std::string& root, const std::string& scenario)
{
    const std::string path = root+"/scanner.log", gate = root+"/prefix-release";
    const bool fault = scenario == "adaptive-progressive-fault" || scenario == "adaptive-crop-fault";
    const bool tiny = scenario == "adaptive-crop-fault" || scenario == "adaptive-crop-success";
    const unsigned width = tiny ? 435u : 303u, height = tiny ? 150u : 600u, stride = (width+7)/8;
    const auto release_gate = [&] {
        std::ofstream file(gate);
        file << "release\n";
        file.close();
        check(file.good(), "release adaptive gate");
    };
    set_mode(h, "Lineart");
    set_word(h, "adaptive-threshold", SANE_TRUE);
    set_word(h, SANE_NAME_SCAN_BR_X, SANE_FIX(width*25.4/300));
    set_word(h, SANE_NAME_SCAN_BR_Y, SANE_FIX(height*25.4/300));
    check(setenv("OPTICBOOK4800_SIM_PREFIX_GATE", gate.c_str(), 1) == 0, "adaptive gate");
    check(setenv("OPTICBOOK4800_SIM_PREFIX_BLOCKS", "1", 1) == 0, "adaptive gate position");
    if (fault) check(setenv("OPTICBOOK4800_SIM_PREFIX_FAULT", "1", 1) == 0, "adaptive fault");
    check(sane_opticbook4800_start(h) == SANE_STATUS_GOOD, "adaptive progressive start");
    SANE_Int fd = -1, got = 0;
    SANE_Byte buffer[4096];
    check(sane_opticbook4800_set_io_mode(h, SANE_TRUE) == SANE_STATUS_GOOD &&
          sane_opticbook4800_get_select_fd(h, &fd) == SANE_STATUS_GOOD, "adaptive nonblocking select");
    const auto ready = [&](long seconds) {
        fd_set set;
        FD_ZERO(&set);
        FD_SET(fd, &set);
        timeval timeout{seconds,0};
        return select(fd+1, &set, nullptr, nullptr, &timeout);
    };
    // At the gate, one complete 64 KiB block is available to the presenter.
    // Gray has no lane delay at 300 dpi; adaptive adds 17 rows of lookahead.
    // The sensor rounds odd widths up, while the packed SANE row retains
    // the requested width. Count completed rows using the raw stride.
    const unsigned raw_width = width + width % 2u;
    const unsigned prefix = (tiny ? height : 65536u/raw_width-17u)*stride;
    unsigned seen = 0;
    while (seen < prefix) {
        check(ready(20) == 1, "adaptive prefix did not wake select");
        check(sane_opticbook4800_read(h, buffer, sizeof buffer, &got) == SANE_STATUS_GOOD,
              "adaptive prefix status");
        for (int i = 0; i < got; ++i)
            check(buffer[i] == adaptive_byte(seen+static_cast<unsigned>(i), width, height),
                  "adaptive progressive pixel differs");
        seen += static_cast<unsigned>(got);
    }
    check(seen == prefix && ready(0) == 0 &&
          sane_opticbook4800_read(h, buffer, sizeof buffer, &got) == SANE_STATUS_GOOD && got == 0 &&
          contents(path).find("IMAGE_COMPLETE\n") == std::string::npos,
          "prefix must not authorize early EOF (even entire top crop)");
    if (fault) {
        release_gate();
        check(ready(20) == 1 && sane_opticbook4800_read(h, buffer, sizeof buffer, &got) ==
              SANE_STATUS_IO_ERROR && got == 0, "adaptive fault exposed as EOF");
        return;
    }
    if (scenario == "adaptive-crop-success") {
        release_gate();
        wait_event(path, "SCAN_RESTED");
        check(ready(20) == 1 && sane_opticbook4800_read(h, buffer, sizeof buffer, &got) ==
              SANE_STATUS_EOF && got == 0, "verified adaptive crop EOF missing");
        sane_opticbook4800_cancel(h);
        return;
    }
    sane_opticbook4800_cancel(h);
    check(ready(0) == 1 && sane_opticbook4800_read(h, buffer, sizeof buffer, &got) ==
          SANE_STATUS_CANCELLED && got == 0, "adaptive partial cancel");
    release_gate();
    // Immediate restart in the same handle after cancellation. Test a
    // tiny crop whose last row is already delivered before raw completion.
    check(unsetenv("OPTICBOOK4800_SIM_PREFIX_GATE") == 0, "clear gate");
    set_word(h, SANE_NAME_SCAN_BR_Y, SANE_FIX(150*25.4/300.0));
    check(sane_opticbook4800_start(h) == SANE_STATUS_GOOD, "adaptive immediate restart");
    const auto deadline = std::chrono::steady_clock::now()+std::chrono::seconds(20);
    while (scanner_log::count_event(path, "SCAN_RESTED") < 1) {
        check(std::chrono::steady_clock::now() < deadline, "unread adaptive frame blocked HOME");
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    check(scanner_log::count_event(path, "CANCEL_RESTED") == 1, "adaptive cancel did not rest");
    seen = 0;
    SANE_Status status;
    while ((status = sane_opticbook4800_read(h, buffer, sizeof buffer, &got)) == SANE_STATUS_GOOD) {
        for (int i = 0; i < got; ++i)
            check(buffer[i] == adaptive_byte(seen+static_cast<unsigned>(i), width, 150),
                  "adaptive restart pixel differs");
        seen += static_cast<unsigned>(got);
    }
    check(status == SANE_STATUS_EOF && seen == 150*stride, "adaptive restart EOF");
    sane_opticbook4800_cancel(h);
}
}

int main(int argc, char** argv)
{
    try {
        check(argc == 3, "Expected state directory and scenario");
        const std::string root(argv[1]), scenario(argv[2]);
        const std::string path = root + "/scanner.log";
        check(setenv("OPTICBOOK4800_SIM_STATE_DIR", root.c_str(), 1) == 0, "state env");
        SANE_Handle h = nullptr;
        check(sane_opticbook4800_init(nullptr, nullptr) == SANE_STATUS_GOOD &&
              sane_opticbook4800_open("opticbook4800", &h) == SANE_STATUS_GOOD,
              "open simulation");
        const auto* res = sane_opticbook4800_get_option_descriptor(
            h, option(h, SANE_NAME_SCAN_RESOLUTION));
        check(res->constraint_type == SANE_CONSTRAINT_RANGE &&
              res->constraint.range->min == 100 && res->constraint.range->max == 1200 &&
              res->constraint.range->quant == 1, "simulation resolution range");
        if (scenario == "all-modes") {
            full_area(h);
            for (const auto dpi : {100u, 200u, 300u, 600u, 1200u})
                for (const auto* mode : {"Color", "Gray", "Lineart"})
                    scan(h, dpi, mode, dpi * 17 / 2, dpi * 117 / 10);
            check(contents(path).find("UNCERTAIN") == std::string::npos,
                  "Successful mode transitions left an incident");
        } else if (scenario == "standby-cold" || scenario == "standby-off-home" ||
                   scenario == "standby-e1-reads" ||
                   scenario == "standby-origin" || scenario.find("standby-e1-fault-") == 0) {
            using namespace opticbook4800;
            auto& sim = simulation::world().sim;
            const auto power = root + "/power";
            { std::ofstream file(power); file << "on 0\n"; }
            check(setenv("OPTICBOOK4800_SIM_POWER_FILE", power.c_str(), 1) == 0, "power env");
            set_word(h, SANE_NAME_SCAN_BR_X, SANE_FIX(12.7));
            set_word(h, SANE_NAME_SCAN_BR_Y, SANE_FIX(12.7));
            if (scenario == "standby-off-home") {
                sim.position = 2200;
                check(set_standby(h, false) == SANE_STATUS_IO_ERROR &&
                      set_standby(h, true) == SANE_STATUS_IO_ERROR &&
                      sim.control_outs == 0 && sim.moves == 0,
                      "off-HOME cold must retain recovery signature without writes");
                scan(h, 300, "Color", 150, 150);
                wait_idle(h);
                check(scanner_log::count_event(path, "RECOVERY_HOMED") == 1, "standard recovery preserved");
            } else if (scenario == "standby-origin") {
                // Deterministically cancel after LockPosition, before scan power.
                // The actual material acquirer shares the process-local journal.
                simulation::SimulationAcquirer acquirer;
                std::atomic<bool> cancel{false};
                sim.request_cancel = &cancel;
                sim.cancel_during_lock = true;
                std::string reason;
                check(acquirer.prepare(reason) == SANE_STATUS_GOOD, "origin fixture prepare");
                const auto status = acquirer.acquire(ImageMode::COLOR, 300, PixelRect{0,0,150,150},
                                                    {}, reason, cancel);
                acquirer.release();
                sim.request_cancel = nullptr;
                check(status == SANE_STATUS_CANCELLED &&
                      scanner_log::count_event(path, "LOCK_RESTED") == 1, "origin fixture LOCK_RESTED");
                { std::ofstream file(power); file << "on 1\n"; }
                check(get_word(h, "scanner-connection") > 0 &&
                      set_standby(h, true) == SANE_STATUS_GOOD &&
                      scanner_log::count_event(path, "HOME_COLD_OBSERVED") == 1,
                      "standby E1 must invalidate pre-power-cycle origin");
                scan(h, 300, "Color", 150, 150);
                wait_idle(h);
                check(sim.lock_feeds > 0 && scanner_log::count_event(path, "LOCK_BEGIN") == 2,
                      "first scan must reference again, not KEEP_ORIGIN");
            } else if (scenario == "standby-cold") {
                // Independent invocation of the shared E1 path, before any scan.
                gl845sim::Gl845Sim expected;
                expected.set_cold_state();
                expected.unacked_write_budget = 7;
                TransactionsE1Link link(expected);
                std::ostringstream detail;
                e1core::ensure_e1_ready(link, detail);
                check(set_standby(h, false) == SANE_STATUS_GOOD && sim.control_outs == 0,
                      "cold disarm without writes");
                check(set_standby(h, true) == SANE_STATUS_GOOD && sim.moves == 0 &&
                      sim.powered_writes == 0 && sim.regs[0x03] == 0 &&
                      (sim.regs[0xa6] & 0x0c) == 0 && sim.log.size() == expected.log.size()+2 &&
                      sim.control_outs == expected.control_outs+2 &&
                      std::equal(expected.log.begin(), expected.log.end(), sim.log.begin()) &&
                      contents(path).empty(), "cold standby matches E1 writes and leaves journal clear");
                const auto tail_start = sim.log.size()+2; // Both armed bits must be disarmed.
                scan(h, 300, "Color", 150, 150);
                wait_idle(h);
                check(scanner_log::count_event(path, "E1_KEPT") == 1 &&
                      scanner_log::count_event(path, "LOCK_BEGIN") == 1 &&
                      scanner_log::count_event(path, "CAL_LINE_1_SENT") == 1 &&
                      scanner_log::count_event(path, "SCAN_RESTED") == 1 &&
                      scanner_log::contains(path, "Firmware timer disarmed before acquisition"),
                      "first acquisition after cold arm is fully referenced and calibrated");
                const std::vector<std::string> tail(sim.log.begin()+tail_start, sim.log.end());
                const auto baseline_start = sim.log.size();
                { std::ofstream file(power); file << "on 1\n"; }
                check(get_word(h, "scanner-connection") > 0, "new cold baseline");
                scan(h, 300, "Color", 150, 150);
                wait_idle(h);
                check(sim.log.size() == baseline_start + expected.log.size() + tail.size() &&
                      std::equal(tail.begin(), tail.end(), sim.log.begin()+baseline_start+expected.log.size()),
                      "post-E1 acquisition writes match ordinary cold scan");
            } else if (scenario == "standby-e1-reads") {
                // Measure the number of required reads of the successful
                // shared operation, then independently stall each read.
                gl845sim::Gl845Sim expected;
                expected.set_cold_state();
                expected.unacked_write_budget = 7;
                TransactionsE1Link link(expected);
                std::ostringstream detail;
                e1core::snapshot(link, detail, "Initial inspection");
                e1core::ensure_e1_ready(link, detail);
                const auto ready = e1core::snapshot(link, detail, "Verified E1");
                check(e1core::counters_zero(link), "reference E1 zero counters");
                standby::set(expected, ready, true);
                const auto read_only = 2*e1core::kBaselineRegisters.size();
                for (unsigned i = 1; i <= expected.register_reads; ++i) {
                    { std::ofstream file(power); file << "on " << i << '\n'; }
                    check(get_word(h, "scanner-connection") > 0, "fresh cold fixture");
                    const auto before = scanner_log::count_event(path, "E1_FAILED");
                    sim.stall_register_read = static_cast<int>(i);
                    check(setenv("OPTICBOOK4800_SIM_FRESH_SESSION", "1", 1) == 0, "independent fault fixture");
                    const auto status = set_standby(h, true);
                    unsetenv("OPTICBOOK4800_SIM_FRESH_SESSION");
                    check(status == SANE_STATUS_IO_ERROR && sim.moves == 0 && sim.powered_writes == 0,
                          "a failed read cannot admit standby or motion");
                    check(scanner_log::count_event(path, "E1_FAILED") == before + (i > read_only),
                          "only post-write faults record E1_FAILED");
                    if (i <= read_only) check(sim.control_outs == 0, "read-only inspection failure wrote");
                    else {
                        const auto writes = sim.control_outs;
                        check(set_standby(h, true) == SANE_STATUS_IO_ERROR && sim.control_outs == writes,
                              "post-write read failure cannot re-arm");
                    }
                }
                std::cout << "Cold standby read faults: " << expected.register_reads << '\n';
            } else {
                // Every E1/GPIO control-OUT, both GPIO acknowledgements and
                // selected early post-write reads; recovery after each fault.
                const auto fault = std::stoi(scenario.substr(std::string("standby-e1-fault-").size()));
                if (fault < 11) sim.fail_control_out_after = fault;
                else if (fault < 13) sim.fail_ack_after = fault - 11;
                else sim.stall_register_read = 52 + fault - 12;
                check(set_standby(h, true) == SANE_STATUS_IO_ERROR &&
                      sim.moves == 0 && sim.powered_writes == 0 &&
                      scanner_log::count_event(path, "E1_FAILED") == 1,
                      "failed cold initialization must record E1_FAILED without motion");
                const auto writes = sim.control_outs;
                check(set_standby(h, true) == SANE_STATUS_IO_ERROR && sim.control_outs == writes,
                      "failed E1 cannot re-arm");
                if (fault != 0) {
                    check(sane_opticbook4800_start(h) == SANE_STATUS_GOOD, "partial E1 scan admission");
                    SANE_Byte buffer[32]; SANE_Int got = 0;
                    check(sane_opticbook4800_read(h, buffer, sizeof buffer, &got) ==
                          SANE_STATUS_IO_ERROR && got == 0, "partial E1 cannot admit acquisition");
                    wait_idle(h);
                    check(sim.control_outs == writes && sim.moves == 0, "partial E1 admission wrote");
                    sane_opticbook4800_cancel(h);
                }
                { std::ofstream file(power); file << "on 1\n"; }
                check(get_word(h, "scanner-connection") > 0, "synthetic power cycle");
                scan(h, 300, "Color", 150, 150);
                wait_idle(h);
                check(scanner_log::count_event(path, "HOME_COLD_OBSERVED") == 1 &&
                      scanner_log::count_event(path, "SCAN_RESTED") == 1,
                      "cold HOME after power cycle allows standard acquisition");
            }
        } else if (scenario == "standby") {
            using opticbook4800::simulation::world;
            auto& sim = world().sim;
            const auto power = root + "/power";
            { std::ofstream file(power); file << "on 0\n"; }
            check(setenv("OPTICBOOK4800_SIM_POWER_FILE", power.c_str(), 1) == 0, "power env");
            const auto initial = get_word(h, "scanner-connection");
            check(initial > 0 && get_word(h, "scanner-present") == SANE_TRUE, "present");
            const auto disarm_count = [&] {
                std::ifstream log(path);
                std::string line;
                unsigned count = 0;
                while (std::getline(log, line))
                    if (line.find("INFO standby: Firmware timer disarmed before acquisition") != std::string::npos)
                        ++count;
                return count;
            };
            // Preference readers/writers must never treat actions as saved values.
            for (const auto* name : {"standby-arm", "standby-disarm"}) {
                const auto index = option(h, name);
                const auto* d = sane_opticbook4800_get_option_descriptor(h, index);
                check(d->type == SANE_TYPE_BUTTON && d->size == 0 &&
                      d->cap == (SANE_CAP_SOFT_SELECT | SANE_CAP_SOFT_DETECT | SANE_CAP_ADVANCED),
                      "standby actions have no readable/persistable value");
                const auto reads = sim.register_reads;
                SANE_Word value = 42;
                check(sane_opticbook4800_control_option(h, index, SANE_ACTION_GET_VALUE,
                       &value, nullptr) == SANE_STATUS_INVAL && value == 42 &&
                      sane_opticbook4800_control_option(h, index, SANE_ACTION_GET_VALUE,
                       nullptr, nullptr) == SANE_STATUS_INVAL &&
                      sane_opticbook4800_control_option(h, index, SANE_ACTION_SET_AUTO,
                       nullptr, nullptr) == SANE_STATUS_INVAL &&
                      sim.register_reads == reads, "button GET/SET_AUTO must not inspect hardware");
            }
            check(sane_opticbook4800_control_option(h, option(h, "scanner-present"),
                      SANE_ACTION_GET_VALUE, nullptr, nullptr) == SANE_STATUS_INVAL &&
                  sane_opticbook4800_control_option(h, option(h, SANE_NAME_SCAN_RESOLUTION),
                      SANE_ACTION_SET_VALUE, nullptr, nullptr) == SANE_STATUS_INVAL,
                  "null remains invalid for ordinary options");
            const auto cold_writes = sim.control_outs;
            check(set_standby(h, false) == SANE_STATUS_GOOD &&
                  sim.control_outs == cold_writes, "cold disarm no-op");
            set_word(h, SANE_NAME_SCAN_BR_X, SANE_FIX(12.7));
            set_word(h, SANE_NAME_SCAN_BR_Y, SANE_FIX(12.7));
            scan(h, 300, "Color", 150, 150);
            wait_idle(h);
            const auto calibration = scanner_log::count_event(path, "CAL_LINE_1_SENT");
            const auto initial_a6 = sim.regs[0xa6];
            check((initial_a6 & 0x0c) == 0x0c, "normal disarmed state");
            check(!scanner_log::contains(path, "Firmware timer disarmed before acquisition"),
                  "ordinary scans do not log an unnecessary disarm");
            sim.vary_a6_input = true;
            const auto outputs = [&] { return sim.regs[0xa6] & sim.regs[0xa7]; };
            const auto initial_outputs = initial_a6 & sim.regs[0xa7];
            check(set_standby(h, true) == SANE_STATUS_GOOD &&
                  outputs() == (initial_outputs & ~0x0c), "verified arm with varying input");
            const auto writes = sim.log.size();
            check(set_standby(h, true) == SANE_STATUS_GOOD && sim.log.size() == writes,
                  "idempotent arm (no write)");
            check(set_standby(h, false) == SANE_STATUS_GOOD && outputs() == initial_outputs &&
                  set_standby(h, true) == SANE_STATUS_GOOD, "explicit 300 dpi disarm and rearm");
            const auto before_moves = sim.regs_at_move.size();
            scan(h, 300, "Color", 150, 150);
            wait_idle(h);
            check((sim.regs[0xa6] & 0x0c) == 0x0c &&
                  scanner_log::count_event(path, "CAL_LINE_1_SENT") == calibration, "cached disarm before scan");
            check(scanner_log::contains(path, "INFO standby: Firmware timer disarmed before acquisition"),
                  "disarm admitted and journalled");
            check(disarm_count() == 1, "one verified disarm entry");
            for (auto i = before_moves; i < sim.regs_at_move.size(); ++i)
                check((sim.regs_at_move[i][0xa6] & 0x0c) == 0x0c, "300 dpi disarmed before MOVE");
            scan(h, 600, "Color", 300, 300);
            wait_idle(h);
            check(disarm_count() == 1, "no entry for already-disarmed admission");
            const auto high = outputs();
            check(high & 0x80, "600 dpi output profile");
            check(set_standby(h, true) == SANE_STATUS_GOOD &&
                  outputs() == (high & ~0x0c) && set_standby(h, false) == SANE_STATUS_GOOD &&
                  outputs() == high, "600 dpi GPIO preservation with varying input");
            check(set_standby(h, true) == SANE_STATUS_GOOD, "600 dpi arm before scan");
            const auto before_high_moves = sim.regs_at_move.size();
            scan(h, 600, "Color", 300, 300);
            wait_idle(h);
            for (auto i = before_high_moves; i < sim.regs_at_move.size(); ++i)
                check((sim.regs_at_move[i][0xa6] & 0x0c) == 0x0c, "600 dpi disarmed before MOVE");
            check(disarm_count() == 2, "600 dpi verified disarm entry");
            for (const bool arm : {true, false}) {
                for (unsigned stage : {0u, 1u}) {
                    for (unsigned fault : {0u, 1u, 2u, 3u}) {
                        check(set_standby(h, !arm) == SANE_STATUS_GOOD, "prepare fault");
                        const auto moves = sim.regs_at_move.size();
                        if (fault == 0) sim.fail_control_out_after = stage;
                        if (fault == 1) sim.fail_ack_after = stage;
                        if (fault == 2) sim.stall_register_read =
                            static_cast<int>(sim.register_reads + 26 + stage + 1);
                        if (fault == 3) sim.flip_register_read =
                            static_cast<int>(sim.register_reads + 26 + stage + 1);
                        check(set_standby(h, arm) == SANE_STATUS_IO_ERROR &&
                              sim.regs_at_move.size() == moves, "standby fault refused without movement");
                        sim.fail_control_out_after = sim.fail_ack_after = sim.stall_register_read =
                            sim.flip_register_read = -1;
                        check(set_standby(h, false) == SANE_STATUS_GOOD &&
                              outputs() == high, "recover GPIO state at recognized rest");
                    }
                }
            }
            // An arm interrupted after the first write still needs a
            // verified disarm on the normal admission path.
            sim.fail_control_out_after = 1;
            check(set_standby(h, true) == SANE_STATUS_IO_ERROR &&
                  (sim.regs[0xa6] & 0x0c) == 0x04, "partially armed fixture");
            sim.fail_control_out_after = -1;
            scan(h, 600, "Color", 300, 300);
            wait_idle(h);
            check(disarm_count() == 3 && (sim.regs[0xa6] & 0x0c) == 0x0c,
                  "partial arm also logged after verified disarm");
            // Fault at the exact boundary before acquisition admission; no
            // new MOVE or motor journal event even if USB disappears.
            check(set_standby(h, true) == SANE_STATUS_GOOD, "arm before expiry race");
            sim.fail_control_out_after = 0;
            sim.fail_control_out_status = -4;
            const auto moves = sim.regs_at_move.size();
            check(sane_opticbook4800_start(h) == SANE_STATUS_GOOD, "expiry race start");
            SANE_Byte buffer[32]; SANE_Int got = 0;
            check(sane_opticbook4800_read(h, buffer, sizeof buffer, &got) == SANE_STATUS_IO_ERROR,
                  "expiry race I/O error");
            wait_idle(h);
            check(sim.regs_at_move.size() == moves, "movement after failed disarm");
            check(disarm_count() == 3, "failed disarm never logged as successful");
            sane_opticbook4800_cancel(h);
            sim.fail_control_out_status = -1;
            check(set_standby(h, false) == SANE_STATUS_GOOD, "repair at rest");
            scan(h, 600, "Color", 300, 300);
            wait_idle(h);
            check(set_standby(h, true) == SANE_STATUS_GOOD, "arm before disappearance");
            { std::ofstream file(power); file << "off\n"; }
            check(get_word(h, "scanner-present") == SANE_FALSE &&
                  get_word(h, "scanner-connection") == 0, "absent USB");
            check(set_standby(h, false) == SANE_STATUS_IO_ERROR &&
                  scanner_log::contains(path, "standby refused: scanner unavailable:") &&
                  !scanner_log::contains(path, "scan refused: scanner unavailable:"),
                  "absent standby refusal has standby context");
            { std::ofstream file(power); file << "on 1\n"; }
            check(get_word(h, "scanner-connection") != initial &&
                  set_standby(h, true) == SANE_STATUS_GOOD &&
                  sim.regs_at_move.empty() && (sim.regs[0xa6] & 0x0c) == 0 &&
                  (sim.regs[0x02] & 0x10) == 0 && sim.regs[0x03] == 0,
                  "cold reattachment armed without motion or lamp");
            const auto before = scanner_log::count_event(path, "CAL_LINE_1_SENT");
            scan(h, 600, "Color", 300, 300);
            wait_idle(h);
            check(scanner_log::count_event(path, "CAL_LINE_1_SENT") == before+1 &&
                  sim.lock_feeds > 0 && disarm_count() == 4, "new attachment reference, disarm and recalibration");
            check(sane_opticbook4800_start(h) == SANE_STATUS_GOOD, "busy scan");
            check(set_standby(h, true) == SANE_STATUS_DEVICE_BUSY, "no arm during scan or unread frame");
            sane_opticbook4800_cancel(h);
            wait_idle(h);
        } else if (scenario == "cancelled-frame-memory") {
            // Reproduce the full RGB 1200-dpi frame retained after an
            // unread successful acquisition. Exercise both read and poll.
            set_word(h, SANE_NAME_SCAN_RESOLUTION, 1200);
            set_mode(h, "Color");
            full_area(h);
            for (unsigned i = 0; i < 2; ++i) {
                check(sane_opticbook4800_start(h) == SANE_STATUS_GOOD, "memory scan start");
                wait_idle(h);
                check(get_word(h, "last-cycle-failed") == SANE_FALSE, "memory scan failed");
                const auto before = resident_kib();
                sane_opticbook4800_cancel(h);
                if (i == 0) {
                    SANE_Byte byte;
                    SANE_Int got;
                    check(sane_opticbook4800_read(h, &byte, 1, &got) == SANE_STATUS_CANCELLED &&
                          got == 0, "cancelled read expected");
                } else {
                    check(get_word(h, "scan-busy") == SANE_FALSE, "cancelled unread frame idle");
                }
                const auto after = resident_kib();
                std::cout << "Memory RSS KiB before=" << before << " after=" << after << '\n';
                // A full 1200-dpi raw frame occupies about 411 MiB.
                check(before > after && before - after > 350u * 1024u, "raw frame remained resident");
            }
        } else if (scenario == "partial") {
            // A below-minimum selection remains editable but cannot start.
            full_area(h);
            set_word(h, SANE_NAME_SCAN_BR_X, SANE_FIX(12.6));
            set_word(h, SANE_NAME_SCAN_BR_Y, SANE_FIX(12.7));
            check(sane_opticbook4800_start(h)==SANE_STATUS_INVAL,"Minimum X not enforced");
            set_word(h, SANE_NAME_SCAN_BR_X, SANE_FIX(12.7));
            set_word(h, SANE_NAME_SCAN_BR_Y, SANE_FIX(12.6));
            check(sane_opticbook4800_start(h)==SANE_STATUS_INVAL,"Minimum Y not enforced");
            set_word(h, SANE_NAME_SCAN_BR_Y, SANE_FIX(12.7));
            scan(h,300,"Color",150,150);
            // Move the selection in both axes, with the first option
            // temporarily making an inverted rectangle. No auto-enlargement.
            const auto area = [&](unsigned dpi,unsigned x,unsigned y,unsigned w,unsigned lines) {
                const auto mm = [dpi](unsigned p) { return SANE_FIX(p*25.4/dpi); };
                set_word(h,SANE_NAME_SCAN_TL_X,mm(x)); set_word(h,SANE_NAME_SCAN_TL_Y,mm(y));
                set_word(h,SANE_NAME_SCAN_BR_X,mm(x+w)); set_word(h,SANE_NAME_SCAN_BR_Y,mm(y+lines));
            };
            area(300,2200,3100,201,201);
            scan(h,300,"Color",201,201,2200,3100);
            area(300,700,1900,181,203);
            scan(h,300,"Color",181,203,700,1900);
            full_area(h);
            scan(h,300,"Color",2550,3510);
            const auto deadline = std::chrono::steady_clock::now()+std::chrono::seconds(20);
            while(scanner_log::count_event(path,"SCAN_RESTED") < 4)
                check(std::chrono::steady_clock::now()<deadline,"Partial/full rest missing");
            check(scanner_log::count_event(path,"CAL_LINE_1_SENT")==1 &&
                  scanner_log::count_event(path,"SCAN_RESTED")==4,
                  "Selection changed calibration identity");
            for(unsigned dpi : {301u,601u,900u,1200u}) {
                const unsigned m=(dpi+1)/2+2;
                area(dpi,31,97,m,m+1);
                for(const auto* mode : {"Color","Gray","Lineart"})
                    scan(h,dpi,mode,m,m+1,31,97);
            }
        } else if (scenario == "adaptive-progressive" || scenario == "adaptive-progressive-fault" ||
                   scenario == "adaptive-crop-fault" || scenario == "adaptive-crop-cancel" ||
                   scenario == "adaptive-crop-success") {
            adaptive_progressive(h, root, scenario);
        } else if (scenario == "progressive" || scenario == "progressive-fault") {
            full_area(h);
            const std::string gate = std::string(argv[1])+"/prefix-release";
            const auto release_gate = [&] {
                std::ofstream file(gate);
                file << "release\n";
                file.close();
                check(file.good(), "release prefix gate");
            };
            check(setenv("OPTICBOOK4800_SIM_PREFIX_GATE", gate.c_str(), 1) == 0, "prefix gate");
            if (scenario == "progressive-fault")
                check(setenv("OPTICBOOK4800_SIM_PREFIX_FAULT", "1", 1) == 0, "prefix fault");
            check(sane_opticbook4800_start(h) == SANE_STATUS_GOOD, "progressive start");
            SANE_Int fd = -1;
            check(sane_opticbook4800_set_io_mode(h, SANE_TRUE) == SANE_STATUS_GOOD &&
                  sane_opticbook4800_get_select_fd(h, &fd) == SANE_STATUS_GOOD, "nonblocking select");
            const auto ready = [&](long seconds) {
                fd_set set;
                FD_ZERO(&set); FD_SET(fd, &set);
                timeval timeout{seconds, 0};
                return select(fd+1, &set, nullptr, nullptr, &timeout);
            };
            check(ready(20) == 1, "partial prefix did not wake select");
            SANE_Byte buffer[65536];
            SANE_Int got = 0;
            std::size_t seen = 0;
            const std::size_t prefix = (8u*65536u/7650u-12u)*7650u;
            while (seen < prefix) {
                check(ready(20) == 1, "prefix readiness");
                check(sane_opticbook4800_read(h, buffer, sizeof buffer, &got) == SANE_STATUS_GOOD,
                      "early read status");
                for (int i = 0; i < got; ++i)
                    check(buffer[i] == output_byte(seen+static_cast<unsigned>(i), 2550, 7650,
                                                   0, 0, 2550, 300, "Color"), "partial pixel");
                seen += static_cast<std::size_t>(got);
            }
            check(seen == prefix && contents(path).find("IMAGE_COMPLETE\n") == std::string::npos,
                  "no pixels delivered during the transfer");
            check(ready(0) == 0, "select remained readable with exhausted prefix");
            if (scenario == "progressive-fault") {
                release_gate();
                check(ready(20) == 1, "failure did not wake select");
                check(sane_opticbook4800_read(h, buffer, sizeof buffer, &got) == SANE_STATUS_IO_ERROR &&
                      got == 0, "partial frame incorrectly completed after disconnect");
            } else {
                // Cancel after partial SANE delivery, not merely after main start.
                sane_opticbook4800_cancel(h);
                check(ready(0) == 1 && sane_opticbook4800_read(h, buffer, sizeof buffer, &got) ==
                      SANE_STATUS_CANCELLED && got == 0, "partial cancel status or wakeup");
                release_gate();
                sane_opticbook4800_close(h);
                check(contents(path).find("CANCEL_RESTED\n") != std::string::npos &&
                      contents(path).find("IMAGE_COMPLETE\n") == std::string::npos,
                      "partial cancel did not rest");
                check(unsetenv("OPTICBOOK4800_SIM_PREFIX_GATE") == 0 &&
                      sane_opticbook4800_open("opticbook4800", &h) == SANE_STATUS_GOOD, "partial restart");
                scan(h, 300, "Color", 2550, 3510);

                // An entire partial crop can be delivered before its final
                // hardware guard row. EOF still requires the last raw bytes.
                set_word(h, SANE_NAME_SCAN_BR_X, SANE_FIX(1075*25.4/300.0));
                set_word(h, SANE_NAME_SCAN_BR_Y, SANE_FIX(150*25.4/300.0));
                check(unlink(gate.c_str()) == 0 &&
                      setenv("OPTICBOOK4800_SIM_PREFIX_GATE", gate.c_str(), 1) == 0, "crop gate");
                check(sane_opticbook4800_start(h) == SANE_STATUS_GOOD, "top crop start");
                std::size_t cropped = 0;
                while (cropped < 1075u*150u*3u) {
                    check(sane_opticbook4800_read(h, buffer, sizeof buffer, &got) == SANE_STATUS_GOOD &&
                          got > 0, "top crop prefix");
                    cropped += static_cast<std::size_t>(got);
                }
                check(cropped == 1075u*150u*3u, "crop byte count");
                check(sane_opticbook4800_set_io_mode(h, SANE_TRUE) == SANE_STATUS_GOOD &&
                      sane_opticbook4800_get_select_fd(h, &fd) == SANE_STATUS_GOOD &&
                      sane_opticbook4800_read(h, buffer, sizeof buffer, &got) == SANE_STATUS_GOOD &&
                      got == 0 && ready(0) == 0, "premature crop EOF");
                release_gate();
                // EOF must become available even with no further frontend reads.
                const auto deadline = std::chrono::steady_clock::now()+std::chrono::seconds(20);
                while (scanner_log::count_event(path, "SCAN_RESTED") < 2) {
                    check(std::chrono::steady_clock::now() < deadline, "slow reader blocked HOME");
                    std::this_thread::sleep_for(std::chrono::milliseconds(2));
                }
                check(ready(0) == 1 && sane_opticbook4800_read(h, buffer, sizeof buffer, &got) ==
                      SANE_STATUS_EOF && got == 0, "verified crop EOF missing");
                sane_opticbook4800_cancel(h);
                check(unsetenv("OPTICBOOK4800_SIM_PREFIX_GATE") == 0, "clear crop gate");
                full_area(h);
                check(sane_opticbook4800_start(h) == SANE_STATUS_GOOD, "slow consumer start");
                const auto slow_deadline = std::chrono::steady_clock::now()+std::chrono::seconds(20);
                while (scanner_log::count_event(path, "SCAN_RESTED") < 3) {
                    check(std::chrono::steady_clock::now() < slow_deadline, "unread frame blocked HOME");
                    std::this_thread::sleep_for(std::chrono::milliseconds(2));
                }
                seen = 0;
                for (;;) {
                    const auto status = sane_opticbook4800_read(h, buffer, sizeof buffer, &got);
                    if (status == SANE_STATUS_EOF) break;
                    check(status == SANE_STATUS_GOOD && got > 0, "unread frame read status");
                    for (int i = 0; i < got; ++i)
                        check(buffer[i] == output_byte(seen+static_cast<unsigned>(i), 2550, 7650,
                                                       0, 0, 2550, 300, "Color"), "unread frame pixel");
                    seen += static_cast<std::size_t>(got);
                }
                check(seen == 7650u*3510u, "unread frame byte count");
                sane_opticbook4800_cancel(h);
            }
        } else if (scenario == "calibration-reuse" || scenario == "custom") {
            full_area(h);
            const auto page = [&](unsigned dpi, const char* mode, bool cached) {
                const auto before = contents(path).size();
                scan(h, dpi, mode, dpi * 17 / 2, dpi * 117 / 10);
                // EOF can precede HOME; only inspect this page's journal
                // after the material completion record.
                const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
                while (contents(path).substr(before).find("SCAN_RESTED\n") == std::string::npos) {
                    check(std::chrono::steady_clock::now() < deadline, "rest did not complete");
                    std::this_thread::sleep_for(std::chrono::milliseconds(2));
                }
                const auto log = contents(path).substr(before);
                check(log.find("SCAN_RESTED\n") != std::string::npos &&
                      log.find("LOCK_HOMED\n") != std::string::npos &&
                      (log.find("CAL_LINE_1_SENT\n") == std::string::npos) == cached,
                      "Wrong calibration reuse decision");
            };
            if (scenario == "custom") {
                page(125, "Gray", false);
                page(150, "Gray", true);
                page(250, "Color", false);
                page(301, "Color", false);
                page(400, "Color", true);
                page(450, "Color", true);
                page(600, "Color", true);
                page(450, "Lineart", false);
                page(601, "Color", false);
                page(601, "Gray", false);
                page(900, "Gray", true);
                page(1200, "Color", false);
            } else {
            page(300, "Color", false);
            page(300, "Color", true);
            page(200, "Color", true);
            page(300, "Gray", false);       // different hardware mode
            page(300, "Lineart", true); // same hardware gray data
            page(600, "Color", false);      // different hardware speed
            page(600, "Color", true);
            page(600, "Gray", false);
            page(600, "Gray", true);
            page(100, "Gray", false);
            page(100, "Gray", true);
            page(100, "Color", false);
            page(100, "Color", true);
            page(1200, "Gray", false);
            page(1200, "Gray", true);
            page(1200, "Color", false);
            page(1200, "Color", true);
            page(300, "Color", false);
            const auto power = root + "/power";
            {
                std::ofstream file(power); file << "on 1\n";
            }
            check(setenv("OPTICBOOK4800_SIM_POWER_FILE", power.c_str(), 1) == 0,
                  "power generation");
            page(300, "Color", false);      // cold snapshot invalidates
            page(300, "Color", true);
            // Cancellation of a reused-calibration scan must leave a
            // usable HOME and discard the cache for the following page.
            const auto before = contents(path).size();
            check(setenv("OPTICBOOK4800_SIM_FIRST_MAIN_BULK_MS", "500", 1) == 0,
                  "delay env");
            check(sane_opticbook4800_start(h) == SANE_STATUS_GOOD, "cached cancel start");
            for (unsigned i = 0; i < 500 &&
                 contents(path).substr(before).find("MAIN_SCAN_SENT\n") == std::string::npos; ++i)
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            check(contents(path).substr(before).find("MAIN_SCAN_SENT\n") != std::string::npos,
                  "cached main start missing");
            sane_opticbook4800_cancel(h);
            SANE_Byte buffer[65536];
            SANE_Int got = 0;
            check(sane_opticbook4800_read(h, buffer, sizeof buffer, &got) == SANE_STATUS_CANCELLED &&
                  got == 0, "cancelled cached image exposed");
            for (unsigned i = 0; i < 1000 &&
                 contents(path).substr(before).find("CANCEL_RESTED\n") == std::string::npos; ++i)
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            check(contents(path).substr(before).find("CANCEL_RESTED\n") != std::string::npos &&
                  contents(path).substr(before).find("CAL_LINE_1_SENT\n") == std::string::npos,
                  "cached cancellation did not rest or was not a hit");
            check(unsetenv("OPTICBOOK4800_SIM_FIRST_MAIN_BULK_MS") == 0, "remove delay");
            // CANCEL_RESTED is logged before the worker releases its lock.
            const auto restart = contents(path).size();
            SANE_Status status = SANE_STATUS_DEVICE_BUSY;
            for (unsigned i = 0; i < 1000 && status == SANE_STATUS_DEVICE_BUSY; ++i) {
                status = sane_opticbook4800_start(h);
                if (status == SANE_STATUS_DEVICE_BUSY)
                    std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            check(status == SANE_STATUS_GOOD, "restart after cached cancellation");
            std::uint64_t seen = 0;
            while ((status = sane_opticbook4800_read(h, buffer, sizeof buffer, &got)) == SANE_STATUS_GOOD)
                seen += got;
            check(status == SANE_STATUS_EOF && seen == 2550u * 3510u * 3u &&
                  contents(path).substr(restart).find("CAL_LINE_1_SENT\n") != std::string::npos,
                  "Cancellation did not invalidate cached calibration");
            sane_opticbook4800_cancel(h);
            // Repeated acquisitions advance the simulated clock beyond
            // the former 30-second lifetime without invalidating the result.
            for (unsigned i = 0; i < 12; ++i) page(300, "Color", true);
            sane_opticbook4800_close(h);
            check(sane_opticbook4800_open("opticbook4800", &h) == SANE_STATUS_GOOD,
                  "reopen");
            full_area(h);
            page(300, "Color", false); // no host cache survives closing a handle
            }
        } else if (scenario == "normal") {
            full_area(h);
            scan(h, 1200, "Color", 10200, 14040);
            scan(h, 600, "Gray", 5100, 7020);
            scan(h, 1200, "Gray", 10200, 14040);
            scan(h, 1200, "Lineart", 10200, 14040);
            // Odd-sized selection near a nonzero origin: advisory preview,
            // hardware crop and 1-bit padding.
            set_word(h, SANE_NAME_PREVIEW, SANE_TRUE);
            const auto mm = [](unsigned px) { return SANE_FIX(px * 25.4 / 1200); };
            set_word(h, SANE_NAME_SCAN_TL_X, mm(31));
            set_word(h, SANE_NAME_SCAN_TL_Y, mm(49));
            set_word(h, SANE_NAME_SCAN_BR_X, mm(632));
            set_word(h, SANE_NAME_SCAN_BR_Y, mm(652));
            scan(h, 1200, "Lineart", 601, 603, 31, 49);
            set_word(h, SANE_NAME_PREVIEW, SANE_FALSE);
            full_area(h);
            scan(h, 300, "Color", 2550, 3510);
            check(contents(path).find("UNCERTAIN") == std::string::npos,
                  "Successful mode transitions left an incident");
        } else if (scenario == "fresh-warm") {
            // A new frontend session without diagnostic history finds the
            // Speed1 rested registers (gray, then RGB) and reuses them through
            // the standard classifier: E1_REAPPLY, LockPosition, no recovery.
            full_area(h);
            const struct { unsigned dpi; const char* mode; unsigned w, h; } steps[] = {
                {1200, "Gray", 10200, 14040}, {1200, "Color", 10200, 14040},
                {300, "Color", 2550, 3510}};
            bool first = true;
            for (const auto& step : steps) {
                if (!first) {
                    sane_opticbook4800_close(h);
                    check(setenv("OPTICBOOK4800_SIM_FRESH_SESSION", "1", 1) == 0 &&
                          ::unlink(path.c_str()) == 0 &&
                          sane_opticbook4800_open("opticbook4800", &h) == SANE_STATUS_GOOD,
                          "fresh frontend setup");
                    full_area(h);
                }
                scan(h, step.dpi, step.mode, step.w, step.h);
                wait_event(path, "SCAN_RESTED");
                const auto log = contents(path);
                check(log.find("SCAN_RESTED\n") != std::string::npos &&
                      log.find("BEGIN_RECOVERY\n") == std::string::npos &&
                      log.find("UNCERTAIN\n") == std::string::npos &&
                      (first || (log.find("E1_REAPPLY\n") != std::string::npos &&
                                 log.find("LOCK_HOMED\n") != std::string::npos)),
                      "Speed1 rested state not reused by a fresh session");
                first = false;
            }
        } else if (scenario == "cancel" || scenario == "cancel-301" || scenario == "cancel-601") {
            set_word(h, SANE_NAME_SCAN_RESOLUTION, scenario == "cancel-301" ? 301 :
                     scenario == "cancel-601" ? 601 : 1200);
            check(setenv("OPTICBOOK4800_SIM_FIRST_MAIN_BULK_MS", "500", 1) == 0, "delay env");
            check(sane_opticbook4800_start(h) == SANE_STATUS_GOOD, "cancel start");
            wait_event(path, "MAIN_SCAN_SENT");
            sane_opticbook4800_cancel(h);
            SANE_Byte buffer[65536];
            SANE_Int got = 0;
            check(sane_opticbook4800_read(h, buffer, sizeof buffer, &got) == SANE_STATUS_CANCELLED &&
                  got == 0, "cancelled data exposed");
            wait_idle(h);
            check(get_word(h, "last-cycle-failed") == SANE_FALSE,
                  "verified cancellation reported as a failed cycle");
            sane_opticbook4800_close(h);  // waits for the verified cancellation suffix
            check(contents(path).find("CANCEL_RESTED\n") != std::string::npos &&
                  contents(path).find("IMAGE_COMPLETE\n") == std::string::npos,
                  "Main-image cancellation did not rest early");
            check(unsetenv("OPTICBOOK4800_SIM_FIRST_MAIN_BULK_MS") == 0 &&
                  sane_opticbook4800_open("opticbook4800", &h) == SANE_STATUS_GOOD, "warm reopen");
            scan(h, 300, "Color", 2550, 3510);
        } else {
            set_word(h, SANE_NAME_SCAN_RESOLUTION, 1200);
            const auto fault = scenario + ":1";
            check(setenv("OPTICBOOK4800_SIM_FAULT", fault.c_str(), 1) == 0, "fault env");
            check(sane_opticbook4800_start(h) == SANE_STATUS_GOOD, "fault start");
            SANE_Byte buffer[1024];
            SANE_Int got = 0;
            check(sane_opticbook4800_read(h, buffer, sizeof buffer, &got) ==
                  SANE_STATUS_IO_ERROR && got == 0, "fault exposed image");
            const auto before = contents(path);
            check(before.find("UNCERTAIN\n") != std::string::npos &&
                  before.find("SCAN_RESTED\n") == std::string::npos &&
                  sane_opticbook4800_start(h) == SANE_STATUS_GOOD &&
                  sane_opticbook4800_read(h, buffer, sizeof buffer, &got) == SANE_STATUS_IO_ERROR &&
                  got == 0 && contents(path) == before, "powered fault did not block motion");
            wait_idle(h);
            check(set_standby(h, true) != SANE_STATUS_GOOD && contents(path) == before,
                  "standby cannot reconcile uncertain state");
        }
        sane_opticbook4800_close(h);
        sane_opticbook4800_exit();
        std::cout << "MULTIRESOLUTION_FRONTEND_OK " << scenario << "\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << "\n";
        return 1;
    }
}
