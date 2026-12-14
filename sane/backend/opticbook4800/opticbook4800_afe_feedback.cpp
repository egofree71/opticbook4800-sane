// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/**
 * @file
 * @brief Integer RGB16 calibration feedback for the three observed sensor speeds.
 *
 * See the class comment for the evidence and its limits. No USB access.
 */

#include "opticbook4800_afe_feedback.h"
#include "opticbook4800_afe_gain.h"

#include <algorithm>

namespace opticbook4800 {
namespace {

// Vendor configuration, Speed4 (150/300 dpi):
// OPTICALBLACK="5,10", LINEDARK=0x100, PIXELDARK=0x250. Speed2, used at
// 600 dpi: OPTICALBLACK="8,20", LINEDARK=0x100, PIXELDARK=0x150. The wide
// line widths are observed (USB): 2597 and 5194 pixels.
constexpr RgbAfeFeedback::SpeedProfile kSpeed4{5, 10, 0x100, 0x250, kPreliminaryWidePixelsSpeed4};
constexpr RgbAfeFeedback::SpeedProfile kSpeed2{8, 20, 0x100, 0x150, kPreliminaryWidePixelsSpeed2};
// Vendor configuration, Speed1; wide line confirmed by USB at 1200 dpi RGB.
constexpr RgbAfeFeedback::SpeedProfile kSpeed1{16, 40, 0x100, 0x150, kPreliminaryWidePixelsSpeed1};
/** Feedback parameters of the area's sensor speed. */
RgbAfeFeedback::SpeedProfile speed_profile(ScanProfile area) noexcept
{
    switch (session_profile(area)) {
        case SessionProfile::DPI1200: return kSpeed1;
        case SessionProfile::DPI600: return kSpeed2;
        case SessionProfile::DPI300: break;
    }

    return kSpeed4;
}
// Observed (USB): the two offset codes written before each pair of reads.
constexpr std::uint16_t kOffsetLow = 0x080;
constexpr std::uint16_t kOffsetHigh = 0x0ff;
constexpr std::int64_t kCodeSpan = kOffsetHigh - kOffsetLow; // 127 codes
// Derived (binary analysis and USB; IMAGE_PIPELINE.md, AFE feedback): take
// the largest eight-pixel sliding average of the wide preliminary line.
constexpr std::size_t kWhiteWindow = 8;

// Datasheet (AD9826): 9-bit sign-magnitude offset: 8 magnitude bits.
constexpr int kOffsetSign = 0x100;
constexpr int kMaxOffsetMagnitude = 255;
// Software policy: highest non-clipped ADC target for preliminary PGA.
constexpr std::uint16_t kWhiteTarget = 65534;

std::uint16_t sample(const std::vector<std::uint8_t>& raw, std::size_t pixel,
                     std::size_t lane)
{
    // Observed (USB): each pixel is three little-endian 16-bit lanes.
    const std::size_t at = pixel * 6 + lane * 2;
    return static_cast<std::uint16_t>(raw[at] | (raw[at + 1] << 8));
}

std::uint16_t encode_offset(int value)
{
    // Datasheet (AD9826): 9-bit sign-magnitude offset, bit 8 is the sign.
    return static_cast<std::uint16_t>(value >= 0 ? value : (kOffsetSign | -value));
}

} // namespace

RgbAfeFeedback::RgbAfeFeedback(ScanProfile area) noexcept
    : speed_(speed_profile(area)) {}

std::array<std::uint16_t, 6> RgbAfeFeedback::final_words() const noexcept
{
    return {{gains_[0], gains_[1], gains_[2],
             encode_offset(offsets_[0]), encode_offset(offsets_[1]), encode_offset(offsets_[2])}};
}

bool RgbAfeFeedback::black_sums(const std::vector<std::uint8_t>& raw,
                                   std::array<std::uint32_t, 3>& sums) const
{
    if (raw.size() != kPreliminaryNarrowPixels * 6) return false;
    for (std::size_t lane = 0; lane < 3; ++lane) {
        sums[lane] = 0;
        for (std::size_t i = 0; i < speed_.black_count; ++i)
            sums[lane] += sample(raw, speed_.black_first + i, lane);
    }

    return true;
}

bool RgbAfeFeedback::solve_offsets()
{
    for (std::size_t lane = 0; lane < 3; ++lane) {
        // No rise between the two codes means the offset writes had no
        // measurable effect: there is nothing to extrapolate from.
        if (high_[lane] <= low_[lane]) return false;
        const std::int64_t rise = std::int64_t(high_[lane]) - low_[lane];

        // Zero crossing 128 - low * 127 / rise, rounded up so that the
        // extrapolated black level is the smallest non-negative one.
        const std::int64_t numerator = kOffsetLow * rise - std::int64_t(low_[lane]) * kCodeSpan;
        std::int64_t code = numerator / rise;
        if (numerator > 0 && numerator % rise != 0) ++code;
        if (code < -kMaxOffsetMagnitude || code > kMaxOffsetMagnitude) {
            offset_limit_mask_ |= 1u << lane;
            code = std::max<std::int64_t>(-kMaxOffsetMagnitude, std::min<std::int64_t>(kMaxOffsetMagnitude, code));
        }

        offsets_[lane] = static_cast<int>(code);
    }

    return true;
}

bool RgbAfeFeedback::raise_offsets(std::uint32_t level)
{
    for (std::size_t lane = 0; lane < 3; ++lane) {
        if (high_[lane] <= low_[lane]) return false;
        const std::int64_t rise = std::int64_t(high_[lane]) - low_[lane];

        // slope = rise / (black_count * kCodeSpan) ADC units per code.
        const std::int64_t steps =
            std::int64_t(level) * std::int64_t(speed_.black_count) * kCodeSpan / rise;
        std::int64_t code = offsets_[lane] + steps;
        if (code > kMaxOffsetMagnitude) {
            offset_limit_mask_ |= 1u << lane;
            code = kMaxOffsetMagnitude;
        }
        offsets_[lane] = static_cast<int>(code);
    }

    return true;
}

void RgbAfeFeedback::append_offsets(std::vector<AfeReferenceWord>& words)
{
    for (std::uint8_t lane = 0; lane < 3; ++lane)
        words.push_back({static_cast<std::uint8_t>(5 + lane),
                         encode_offset(offsets_[lane])});
}

bool RgbAfeFeedback::select_initial_words(std::vector<AfeReferenceWord>& words)
{
    words.clear();
    if (stage_ != Stage::INITIAL) return fail();
    for (std::uint8_t lane = 0; lane < 3; ++lane)
        words.push_back({static_cast<std::uint8_t>(2 + lane), 0x000});
    for (std::uint8_t lane = 0; lane < 3; ++lane)
        words.push_back({static_cast<std::uint8_t>(5 + lane), kOffsetLow});
    stage_ = Stage::LINE0;
    return true;
}

bool RgbAfeFeedback::select_feedback_words(
    unsigned step, const std::vector<std::uint8_t>& raw,
    std::vector<AfeReferenceWord>& words)
{
    words.clear();
    const auto probe_high = [&words]() {
        for (std::uint8_t lane = 0; lane < 3; ++lane)
            words.push_back({static_cast<std::uint8_t>(5 + lane), kOffsetHigh});
    };
    if (step == 0 && stage_ == Stage::LINE0) {
        if (!black_sums(raw, low_)) return fail();
        probe_high();
        stage_ = Stage::LINE1;
        return true;
    }

    if (step == 1 && stage_ == Stage::LINE1) {
        if (!black_sums(raw, high_) || !solve_offsets()) return fail();
        append_offsets(words);
        for (std::uint8_t lane = 0; lane < 3; ++lane)
            words.push_back({static_cast<std::uint8_t>(2 + lane), 0x000});
        stage_ = Stage::LINE2;
        return true;
    }

    if (step == 2 && stage_ == Stage::LINE2) {
        if (raw.size() != speed_.wide_pixels * 6) return fail();
        for (std::size_t lane = 0; lane < 3; ++lane) {
            std::uint32_t window = 0, best = 0;
            for (std::size_t pixel = 0; pixel < speed_.wide_pixels; ++pixel) {
                window += sample(raw, pixel, lane);
                if (pixel >= kWhiteWindow)
                    window -= sample(raw, pixel - kWhiteWindow, lane);
                if (pixel + 1 >= kWhiteWindow) best = std::max(best, window);
            }

            const auto level = static_cast<std::uint16_t>(best / kWhiteWindow);
            white_levels_[lane] = level;
            if (level == 0) return fail(); // Unlit line: no defined gain.
            std::uint8_t code = 0;
            if (level >= kAdcFullScale) {
                white_saturation_mask_ |= 1u << lane; // Clipped at minimum gain.
            } else if (!estimate_afe_pga_code(0, level, kWhiteTarget, code)) {
                gain_limit_mask_ |= 1u << lane; // Target needs more than the PGA maximum.
                code = kMaxPgaCode;
            }

            gains_[lane] = code;
        }

        for (std::uint8_t lane = 0; lane < 3; ++lane)
            words.push_back({static_cast<std::uint8_t>(2 + lane), gains_[lane]});
        for (std::uint8_t lane = 0; lane < 3; ++lane)
            words.push_back({static_cast<std::uint8_t>(5 + lane), kOffsetLow});
        stage_ = Stage::LINE3;
        return true;
    }

    if (step == 3 && stage_ == Stage::LINE3) {
        if (!black_sums(raw, low_)) return fail();
        probe_high();
        stage_ = Stage::LINE4;
        return true;
    }

    if (step == 4 && stage_ == Stage::LINE4) {
        if (!black_sums(raw, high_) || !solve_offsets()) return fail();
        append_offsets(words);
        stage_ = Stage::DARK;
        return true;
    }

    return fail();
}

bool RgbAfeFeedback::select_dark_words(std::vector<AfeReferenceWord>& words)
{
    words.clear();
    if (stage_ != Stage::DARK || !raise_offsets(speed_.line_dark)) return fail();
    append_offsets(words);
    stage_ = Stage::BRIGHT;
    return true;
}

bool RgbAfeFeedback::select_bright_words(std::vector<AfeReferenceWord>& words)
{
    words.clear();
    if (stage_ != Stage::BRIGHT || !raise_offsets(speed_.pixel_dark)) return fail();
    append_offsets(words);
    stage_ = Stage::DONE;
    return true;
}

} // namespace opticbook4800
