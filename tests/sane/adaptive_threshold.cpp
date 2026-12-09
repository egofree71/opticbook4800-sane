// SPDX-License-Identifier: GPL-2.0-or-later

/** @file @brief Independent offline Sauvola oracle, stream and memory checks. */
#include "opticbook4800_adaptive_threshold.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>
#include <stdexcept>
#include <string>
#include <vector>

using namespace opticbook4800;

namespace {

bool forbid_allocations = false;

void* allocate(std::size_t n)
{
    if (forbid_allocations) throw std::bad_alloc();
    if (void* p = std::malloc(n ? n : 1)) return p;
    throw std::bad_alloc();
}

void check(bool condition, const char* message)
{
    if (!condition) {
        std::fprintf(stderr, "FAILED: %s\n", message);
        std::exit(1);
    }
}

unsigned oracle_window(unsigned dpi)
{
    unsigned w = static_cast<unsigned>(std::round(3.0*dpi/25.4));
    w = std::max(3u, w);
    return w%2 ? w : w+1;
}

std::vector<std::uint8_t> oracle(const std::vector<std::uint8_t>& input,
                                  unsigned width, unsigned height, unsigned dpi)
{
    const int radius = static_cast<int>(oracle_window(dpi)/2);
    const auto n = static_cast<std::uint64_t>((2*radius+1)*(2*radius+1));
    const std::size_t stride = (width+7u)/8u;
    std::vector<std::uint8_t> output(height*stride);
    // Directly enumerate the entire replicated window, independently of
    // the production ring and rolling sums.
    for (unsigned y = 0; y < height; ++y) {
        for (unsigned x = 0; x < width; ++x) {
            std::uint64_t sum = 0, square = 0;
            for (int dy = -radius; dy <= radius; ++dy) {
                const auto yy = static_cast<unsigned>(std::max(0, std::min(
                    static_cast<int>(height)-1, static_cast<int>(y)+dy)));
                for (int dx = -radius; dx <= radius; ++dx) {
                    const auto xx = static_cast<unsigned>(std::max(0, std::min(
                        static_cast<int>(width)-1, static_cast<int>(x)+dx)));
                    const std::uint64_t g = input[yy*width+xx];
                    sum += g;
                    square += g*g;
                }
            }
            // Exact inclusive decision with integer moments (independent of
            // floating-point rounding): g <= T iff A <= S*sqrt(D).
            __extension__ typedef unsigned __int128 wide;
            const auto value = input[y*width+x];
            const auto s = sum, q = square, area = n;
            const auto left = 640*area*area*value, base = 512*area*s;
            const auto d = area*q-s*s;
            const bool below = left <= base ||
                static_cast<wide>(left-base)*(left-base) <= static_cast<wide>(s)*s*d;
            if (value <= 53 || below)
                output[y*stride+x/8] |= static_cast<std::uint8_t>(0x80u >> (x%8));
        }
    }
    return output;
}

void conformance(const std::vector<std::uint8_t>& input, unsigned width,
                 unsigned height, unsigned dpi)
{
    const auto expected = oracle(input, width, height, dpi);
    const std::size_t stride = (width+7u)/8u;
    // Reuse the input allocation, as in Device::run. Vary the simulated
    // publication boundaries and compare each published prefix immediately.
    for (unsigned block : {1u, 7u, 23u}) {
        auto frame = input;
        AdaptiveThreshold renderer(width, height, dpi);
        check(renderer.working_bytes() == static_cast<std::size_t>(width)*
              (oracle_window(dpi)+8u), "bounded scratch");
        unsigned consumed = 0;
        forbid_allocations = true;
        while (consumed < height) {
            const unsigned stop = std::min(height, consumed+block);
            while (consumed < stop) {
                const auto before = renderer.rows_written();
                const bool emitted = renderer.push(frame.data()+consumed*width,
                                                    frame.data()+before*stride);
                ++consumed;
                const unsigned ready = consumed > oracle_window(dpi)/2
                    ? consumed-oracle_window(dpi)/2 : 0u;
                check(renderer.rows_written() == ready &&
                      emitted == (ready != before), "stream lookahead");
            }
            check(std::memcmp(expected.data(), frame.data(),
                              renderer.rows_written()*stride) == 0, "immutable prefix and packing");
            check(std::equal(input.begin()+consumed*width, input.end(),
                             frame.begin()+consumed*width), "unconsumed gray overwritten");
        }
        while (renderer.rows_written() < height)
            check(renderer.finish_row(frame.data()+renderer.rows_written()*stride), "bottom flush");
        check(!renderer.finish_row(frame.data()), "duplicate finish");
        forbid_allocations = false;
        check(std::equal(expected.begin(), expected.end(), frame.begin()), "oracle mismatch");
    }
}

std::vector<std::uint8_t> pattern(unsigned w, unsigned h, unsigned kind)
{
    std::vector<std::uint8_t> result(w*h);
    std::uint32_t seed = 567890;
    for (unsigned y = 0; y < h; ++y)
        for (unsigned x = 0; x < w; ++x) {
            seed = seed*1664525u+1013904223u;
            unsigned value = seed >> 24;
            if (kind == 1) value = (x*13+y*5)%256;
            if (kind == 2) value = (x+y)%2 ? 0 : 255;
            if (kind == 3) value = (x%23 < 3 || y%17 < 4) ? 150u : 190u+value%12;
            if (kind == 4) value = x%19 == 0 ? 104u : 130u+value%5;
            result[y*w+x] = static_cast<std::uint8_t>(value);
        }
    return result;
}

void tests()
{
    for (unsigned dpi = 100; dpi <= 1200; ++dpi)
        check(adaptive_window(dpi) == oracle_window(dpi), "window for every supported dpi");
    bool rejected = false;
    try { adaptive_window(99); } catch (const std::invalid_argument&) { rejected = true; }
    check(rejected, "low unsupported dpi");
    rejected = false;
    try { adaptive_window(1201); } catch (const std::invalid_argument&) { rejected = true; }
    check(rejected, "high unsupported dpi");
    rejected = false;
    try { AdaptiveThreshold bad(0, 9, 300); } catch (const std::invalid_argument&) { rejected = true; }
    check(rejected, "empty crop rejected");
    for (unsigned dpi : {100u, 150u, 200u, 300u, 301u, 487u, 600u, 1200u}) {
        for (unsigned value : {0u, 52u, 53u, 54u, 128u, 255u}) {
            conformance({static_cast<std::uint8_t>(value)}, 1, 1, dpi);
            conformance(std::vector<std::uint8_t>(11, static_cast<std::uint8_t>(value)),
                        11, 1, dpi);
        }
        for (unsigned kind = 0; kind < 5; ++kind) {
            conformance(pattern(9, 5, kind), 9, 5, dpi);
            conformance(pattern(1, 153, kind), 1, 153, dpi);
            conformance(pattern(17, 1, kind), 17, 1, dpi);
        }
    }
    for (unsigned kind = 0; kind < 5; ++kind) {
        conformance(pattern(41, 63, kind), 41, 63, 100);
        conformance(pattern(71, 75, kind), 71, 75, 300);
    }
    conformance(pattern(17, 160, 0), 17, 160, 1200);
    // Exact threshold equality above the dark floor: a 13x13 window
    // with mean 100 and population stddev 64 has T=90. Symmetric pairs
    // give the stated moments; put the sample 90 at its center.
    std::vector<std::uint8_t> tie;
    tie.push_back(100);
    for (unsigned deviation : {10u, 6u, 50u, 74u}) {
        tie.push_back(static_cast<std::uint8_t>(100-deviation));
        tie.push_back(static_cast<std::uint8_t>(100+deviation));
    }
    for (unsigned i = 0; i < 80; ++i) {
        tie.push_back(35);
        tie.push_back(165);
    }
    std::swap(tie[84], tie[1]);
    AdaptiveThreshold exact(13, 13, 100);
    std::vector<std::uint8_t> packed(26);
    for (unsigned y = 0; y < 13; ++y)
        exact.push(tie.data()+y*13, packed.data()+exact.rows_written()*2);
    while (exact.rows_written() < 13)
        exact.finish_row(packed.data()+exact.rows_written()*2);
    check((packed[12] & 0x02u) != 0, "inclusive exact threshold");
    conformance(tie, 13, 13, 100);
    // Tiny perturbations on either side of equality.
    --tie[0];
    conformance(tie, 13, 13, 100);
    tie[0] += 2;
    conformance(tie, 13, 13, 100);
    // A tie (T == 54 exactly) with a non-integer mean: plain double
    // arithmetic computes T = 53.999999999999993 and would answer white.
    const std::uint8_t pale_tie[169] = {
        56,64,53,63,68,62,59,73,55,93,28,36,64,85,78,46,37,73,55,40,45,71,69,51,41,80,61,74,
        221,64,72,33,70,58,45,70,62,56,69,54,59,68,80,69,50,89,53,73,93,78,80,62,53,72,48,52,
        47,72,67,76,59,90,66,54,53,50,89,58,62,60,69,99,68,64,55,49,38,64,65,27,50,0,58,76,54,
        74,75,60,44,67,79,65,61,58,74,52,77,41,47,92,79,43,76,61,50,49,49,58,71,72,66,54,82,
        80,82,65,61,85,67,61,61,90,47,69,69,81,65,71,69,48,68,64,60,79,81,98,43,103,58,70,48,
        76,66,41,91,87,81,88,44,76,65,49,70,43,56,75,62,68,77,71,49,77,91,60,41,81,80,70,59};
    std::vector<std::uint8_t> pale(pale_tie, pale_tie+169);
    check(oracle(pale, 13, 13, 100)[6*2] & 0x02u, "oracle: exact tie with fractional mean");
    conformance(pale, 13, 13, 100);
    std::puts("ADAPTIVE_THRESHOLD_OK");
}

void bench()
{
    for (unsigned dpi : {300u, 600u, 1200u}) {
        const unsigned w = dpi*17/2, h = dpi*117/10;
        auto image = pattern(w, h, 0);
        AdaptiveThreshold renderer(w, h, dpi);
        const std::size_t stride = (w+7u)/8u;
        const auto before = std::chrono::steady_clock::now();
        for (unsigned y = 0; y < h; ++y)
            renderer.push(image.data()+y*w, image.data()+renderer.rows_written()*stride);
        while (renderer.rows_written() < h)
            renderer.finish_row(image.data()+renderer.rows_written()*stride);
        const auto seconds = std::chrono::duration<double>(
            std::chrono::steady_clock::now()-before).count();
        std::printf("%u dpi %u x %u %.6f s %zu scratch bytes\n",
                    dpi, w, h, seconds, renderer.working_bytes());
    }
}

// Raw stdin/stdout permits optional external conformance against privately
// held data without incorporating any such data into the test fixtures.
void raw(unsigned w, unsigned h, unsigned dpi)
{
    AdaptiveThreshold renderer(w, h, dpi);
    std::vector<std::uint8_t> gray(w), packed((w+7u)/8u);
    const auto write = [&] {
        check(std::fwrite(packed.data(), 1, packed.size(), stdout) == packed.size(), "write");
    };
    for (unsigned y = 0; y < h; ++y) {
        check(std::fread(gray.data(), 1, w, stdin) == w, "read");
        if (renderer.push(gray.data(), packed.data())) write();
    }
    while (renderer.finish_row(packed.data())) write();
}

} // namespace

void* operator new(std::size_t n) { return allocate(n); }
void* operator new[](std::size_t n) { return allocate(n); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

int main(int argc, char** argv)
{
    if (argc == 2 && !std::strcmp(argv[1], "--benchmark")) bench();
    else if (argc == 5 && !std::strcmp(argv[1], "--raw"))
        raw(static_cast<unsigned>(std::stoul(argv[2])),
            static_cast<unsigned>(std::stoul(argv[3])),
            static_cast<unsigned>(std::stoul(argv[4])));
    else tests();
}
