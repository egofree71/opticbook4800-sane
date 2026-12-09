// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/** @file @brief Host-only local Sauvola threshold with bounded row storage. */
#include "opticbook4800_adaptive_threshold.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace opticbook4800 {

unsigned adaptive_window(unsigned dpi)
{
    if (dpi < 100 || dpi > 1200) throw std::invalid_argument("adaptive resolution");
    // Round 3*dpi/25.4 to the nearest integer, then round even sizes up.
    return std::max(3u, (30u*dpi+127u)/254u) | 1u;
}

namespace {

std::size_t ring_size(unsigned width, unsigned height, unsigned window)
{
    if (!width || !height || height > std::numeric_limits<unsigned>::max()-window ||
        width > std::numeric_limits<std::size_t>::max()/window ||
        width > std::numeric_limits<unsigned>::max()-window)
        throw std::invalid_argument("adaptive geometry");
    return static_cast<std::size_t>(width)*window;
}

// At W <= 143, a column square sum is <= 9,298,575, and a
// square-window sum <= 1,329,696,225. Both fit unsigned 32 bits.
static_assert(143ull*143*255*255 <= std::numeric_limits<std::uint32_t>::max(),
              "adaptive sum bound");

// Resolve comparisons near an integer threshold exactly. Derived
// (arithmetic): g <= T iff 640*N*N*g - 512*N*S <= S*sqrt(N*Q-S*S), where
// S and Q are the window sums. Operands fit 64 bits; the squared comparison
// fits 128 bits, so equality and near-equality are decided exactly.
bool near_threshold(std::uint8_t g, std::uint64_t n, std::uint64_t s, std::uint64_t q) noexcept
{
    const auto left = 640*n*n*g;
    const auto base = 512*n*s;
    if (left <= base) return true;
    // Both sides are non-negative: compare squares exactly in 128 bits
    // ((left-base) < 2^47, s*s*d < 2^90 at W <= 143).
    __extension__ typedef unsigned __int128 wide;
    const auto difference = static_cast<wide>(left-base);
    return difference*difference <= static_cast<wide>(s)*s*(n*q-s*s);
}

} // namespace

AdaptiveThreshold::AdaptiveThreshold(unsigned width, unsigned height, unsigned dpi)
    : width_(width), height_(height), window_(adaptive_window(dpi)), radius_(window_/2),
      inverse_area_(1.0/(window_*window_)), ring_(ring_size(width, height, window_)),
      sums_(width), squares_(width)
{}

std::size_t AdaptiveThreshold::working_bytes() const noexcept
{
    return ring_.size()+(sums_.size()+squares_.size())*sizeof(std::uint32_t);
}

const std::uint8_t* AdaptiveThreshold::row(unsigned index) const noexcept
{
    return ring_.data()+static_cast<std::size_t>(index%window_)*width_;
}

void AdaptiveThreshold::remove_oldest() noexcept
{
    if (advanced_ <= radius_) return;
    // Before the first output, row zero represents radius+1 copies.
    // Remove one copy per step, then remove actual outgoing rows.
    const auto* old = row(advanced_ < window_ ? 0u : advanced_-window_);
    for (unsigned x = 0; x < width_; ++x) {
        const std::uint32_t g = old[x];
        sums_[x] -= g;
        squares_[x] -= g*g;
    }
}

void AdaptiveThreshold::add(const std::uint8_t* samples, unsigned weight) noexcept
{
    for (unsigned x = 0; x < width_; ++x) {
        const std::uint32_t g = samples[x];
        sums_[x] += weight*g;
        squares_[x] += weight*g*g;
    }
    ++advanced_;
}

bool AdaptiveThreshold::push(const std::uint8_t* gray, std::uint8_t* packed)
{
    if (consumed_ >= height_) throw std::logic_error("too many adaptive rows");
    // Remove before overwriting the ring slot. W rows suffice: the oldest
    // sample is no longer needed, and the center row is still in the ring.
    remove_oldest();
    auto* next = ring_.data()+static_cast<std::size_t>(consumed_%window_)*width_;
    std::memcpy(next, gray, width_);
    add(next, consumed_ == 0 ? radius_+1 : 1u);
    ++consumed_;
    if (advanced_ <= radius_) return false;
    emit(packed);
    return true;
}

bool AdaptiveThreshold::finish_row(std::uint8_t* packed)
{
    if (consumed_ != height_) throw std::logic_error("incomplete adaptive input");
    if (written_ == height_) return false;
    // No virtual row needs its own slot: outgoing and center indices are
    // always real, and the last real row remains intact for replication.
    if (advanced_ <= radius_) {
        // A very short crop has not emitted even its first row. Account
        // for all missing lookahead copies in a single column pass.
        const unsigned copies = radius_+1-advanced_;
        add(row(height_-1), copies);
        advanced_ += copies-1;
    } else {
        remove_oldest();
        add(row(height_-1), 1u);
    }
    emit(packed);
    return true;
}

void AdaptiveThreshold::emit(std::uint8_t* packed) noexcept
{
    const auto* center = row(written_);
    std::uint32_t sum = (radius_+1)*sums_[0], square = (radius_+1)*squares_[0];
    const unsigned last = std::min(radius_, width_-1);
    for (unsigned x = 1; x <= last; ++x) {
        sum += sums_[x];
        square += squares_[x];
    }
    // A narrow crop may end inside the first window. Fold replicated
    // columns into one multiplication, even when width is only one.
    sum += (radius_-last)*sums_[width_-1];
    square += (radius_-last)*squares_[width_-1];
    std::memset(packed, 0, (static_cast<std::size_t>(width_)+7)/8);
    for (unsigned x = 0; x < width_; ++x) {
        const auto g = center[x];
        // Software policy: Sauvola k=.20, R=128, inclusive dark floor
        // 53 to preserve uniformly dark margins. Population variance.
        bool black = g <= 53;
        if (!black) {
            const double mean = sum*inverse_area_;
            const double variance = std::max(0.0, square*inverse_area_-mean*mean);
            const double threshold = mean*(1.0+0.20*(std::sqrt(variance)/128.0-1.0));
            black = std::abs(g-threshold) < 1e-9
                ? near_threshold(g, window_*window_, sum, square) : g <= threshold;
        }
        if (black) packed[x/8] |= static_cast<std::uint8_t>(0x80u >> (x%8));
        // Subtract before adding (never form a potentially negative
        // unsigned difference). Replicate the nearest column at each edge.
        const unsigned left = x < radius_ ? 0u : x-radius_;
        const unsigned right = std::min(x+radius_+1, width_-1);
        sum -= sums_[left];
        sum += sums_[right];
        square -= squares_[left];
        square += squares_[right];
    }
    ++written_;
}

} // namespace opticbook4800
