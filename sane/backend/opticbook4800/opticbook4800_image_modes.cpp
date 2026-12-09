// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/** @file @brief RGB registration, reduction, and presentation processing. */
#include "opticbook4800_image_modes.h"
#include <algorithm>
#include <cstring>

namespace opticbook4800 {

namespace {
struct AreaSpan {
    unsigned first, last, first_weight, last_weight;
};

std::vector<AreaSpan> area_spans(unsigned source, unsigned target, unsigned count,
                                 unsigned output0 = 0, unsigned raw0 = 0)
{
    std::vector<AreaSpan> spans;
    spans.reserve(count);
    for (unsigned j = 0; j < count; ++j) {
        const std::uint64_t left = static_cast<std::uint64_t>(j + output0) * source;
        const auto right = left + source;
        const auto first = static_cast<unsigned>(left / target);
        const auto last = static_cast<unsigned>((right - 1) / target);
        if (first < raw0) throw std::invalid_argument("Span precedes raw origin");
        spans.push_back({first - raw0, last - raw0, static_cast<unsigned>(
            std::min(right, (static_cast<std::uint64_t>(first) + 1)*target) - left),
            static_cast<unsigned>(right - static_cast<std::uint64_t>(last)*target)});
    }

    return spans;
}

// Integer overlap weights and truncation order are identical for whole-frame
// and progressive presentation. The vertical destination may be its first
// source row, since all accumulation finishes before any output write.
template<class Span>
void reduce_vertical_row(const std::uint8_t* first, std::uint8_t* dst,
                         std::size_t stride, const Span& s, unsigned requested,
                         unsigned y_dpi, std::vector<std::uint32_t>& sum)
{
    if (s.first == s.last) {
        if (dst != first) std::memmove(dst, first, stride);
        return;
    }
    for (std::size_t j = 0; j < stride; ++j) sum[j] = first[j]*s.first_weight;
    for (unsigned k = s.first+1; k <= s.last; ++k) {
        const auto weight = k == s.last ? s.last_weight : requested;
        const auto* row = first+(k-s.first)*stride;
        for (std::size_t j = 0; j < stride; ++j) sum[j] += row[j]*weight;
    }
    for (std::size_t j = 0; j < stride; ++j)
        dst[j] = static_cast<std::uint8_t>(sum[j]/y_dpi);
}

template<class Span>
void reduce_horizontal_row(const std::uint8_t* src, std::uint8_t* dst,
                           const std::vector<Span>& spans, unsigned channels,
                           unsigned requested, unsigned x_dpi)
{
    for (const auto& s : spans) {
        for (unsigned c = 0; c < channels; ++c) {
            unsigned sum = src[s.first*channels+c]*s.first_weight;
            for (unsigned k = s.first+1; k <= s.last; ++k)
                sum += src[k*channels+c]*(k == s.last ? s.last_weight : requested);
            *dst++ = static_cast<std::uint8_t>(sum/x_dpi);
        }
    }
}
}

void reduce_area_in_place(std::vector<std::uint8_t>& pixels, unsigned width, unsigned rows,
                          unsigned channels, unsigned x_dpi, unsigned y_dpi,
                          unsigned requested, unsigned out_width, unsigned out_rows)
{
    if (!width || !rows || width > 0xffffu || rows > 0xffffu || !out_width || !out_rows ||
        (channels != 1 && channels != 3) || !requested ||
        x_dpi < requested || y_dpi < requested || x_dpi > kNativeCcdDpi || y_dpi > kNativeCcdDpi ||
        static_cast<std::uint64_t>(out_width)*x_dpi > static_cast<std::uint64_t>(width)*requested ||
        static_cast<std::uint64_t>(out_rows)*y_dpi > static_cast<std::uint64_t>(rows)*requested ||
        static_cast<std::uint64_t>(width)*rows*channels != pixels.size())
        throw std::invalid_argument("Area reduction geometry mismatch");

    const std::size_t stride = static_cast<std::size_t>(width)*channels;
    const std::size_t dest_stride = static_cast<std::size_t>(out_width)*channels;

    if (y_dpi != requested) {
        const auto spans = area_spans(y_dpi, requested, out_rows);
        std::vector<std::uint32_t> sum(stride);

        for (unsigned y = 0; y < out_rows; ++y) {
            const auto& s = spans[y];
            const auto* first = pixels.data() + s.first*stride;
            reduce_vertical_row(first, pixels.data()+y*stride, stride, s, requested, y_dpi, sum);
        }
    }

    if (x_dpi == requested) {
        if (dest_stride != stride)
            for (unsigned y = 0; y < out_rows; ++y)
                std::memmove(pixels.data()+y*dest_stride, pixels.data()+y*stride, dest_stride);
    } else {
        const auto spans = area_spans(x_dpi, requested, out_width);
        for (unsigned y = 0; y < out_rows; ++y) {
            const auto* src = pixels.data()+y*stride;
            auto* dst = pixels.data()+y*dest_stride;
            reduce_horizontal_row(src, dst, spans, channels, requested, x_dpi);
        }
    }

    pixels.resize(dest_stride*out_rows);
}

ScanPresentation::ScanPresentation(const ScanPlan& plan) : plan_(plan)
{
    const auto& frame = plan.frame;
    const unsigned channels = frame.bytes_per_pixel;
    const unsigned width = frame.width_pixels;
    const std::size_t stride = static_cast<std::size_t>(width)*channels;
    if (static_cast<std::uint64_t>(stride)*frame.raw_lines != frame.declared_bytes ||
        (channels != 1 && channels != 3) || !width || !plan.source_lines ||
        plan.source_lines + plan.alignment_rows() > frame.raw_lines ||
        !plan.requested || plan.x_dpi < plan.requested || plan.y_dpi < plan.requested ||
        !plan.output_width || !plan.output_lines ||
        static_cast<std::uint64_t>(plan.output_x0 + plan.output_width)*plan.x_dpi >
            static_cast<std::uint64_t>(plan.raw_x0 + width)*plan.requested ||
        static_cast<std::uint64_t>(plan.output_y0 + plan.output_lines)*plan.y_dpi >
            static_cast<std::uint64_t>(plan.raw_y0 + plan.source_lines)*plan.requested)
        throw std::invalid_argument("Invalid presentation geometry");

    for (unsigned p = 0; p < 2; ++p)
        for (unsigned c = 0; c < channels; ++c) {
            const unsigned units = (kCcdLanePitchRows*c + (plan.staggered() ? kCcdParityRows*p : 0u))*plan.y_dpi;
            shifts_[p][c] = {units/kNativeCcdDpi, units%kNativeCcdDpi};
            fractional_ |= shifts_[p][c].fraction != 0;
        }
    for (const auto& s : area_spans(plan.x_dpi, plan.requested, plan.output_width,
                                    plan.output_x0, plan.raw_x0))
        x_spans_.push_back({s.first, s.last, s.first_weight, s.last_weight});
    for (const auto& s : area_spans(plan.y_dpi, plan.requested, plan.output_lines,
                                    plan.output_y0, plan.raw_y0))
        y_spans_.push_back({s.first, s.last, s.first_weight, s.last_weight});
    if (plan.y_dpi != plan.requested) sum_.resize(stride);
}

unsigned ScanPresentation::advance(std::vector<std::uint8_t>& raw, std::size_t ready_bytes)
{
    const auto& plan = plan_;
    const auto& frame = plan.frame;
    const unsigned channels = frame.bytes_per_pixel;
    const unsigned width = frame.width_pixels;
    const std::size_t stride = static_cast<std::size_t>(width)*channels;
    if (raw.size() != frame.declared_bytes || ready_bytes > raw.size())
        throw std::invalid_argument("Raw frame does not match scan plan");
    const unsigned received = static_cast<unsigned>(ready_bytes/stride);
    const unsigned lookahead = plan.alignment_rows();
    const unsigned rows = std::min(plan.source_lines, received > lookahead ? received-lookahead : 0u);

    // Align only rows with their full positive CCD lookahead already received.
    // Forward traversal never overwrites a later input row or another lane.
    if (channels == 3 || plan.staggered()) {
        const bool stagger = plan.staggered();
        for (unsigned y = aligned_; y < rows; ++y) {
            auto* dst = raw.data()+y*stride;

            if (!stagger && !fractional_) {
                const auto* green = dst+shifts_[0][1].row*stride;
                const auto* blue = dst+shifts_[0][2].row*stride;
                for (unsigned x = 0; x < width; ++x) {
                    dst[3u*x+1] = green[3u*x+1];
                    dst[3u*x+2] = blue[3u*x+2];
                }
            } else if (!fractional_ && stagger && !(plan.raw_x0 & 1u)) {
                // Native Speed1 and exact integer offsets (e.g. 900 dpi)
                // need no multiplication or division in the pixel loop.
                const auto* odd = dst + shifts_[1][0].row * stride;
                if (channels == 1) {
                    for (unsigned x = 1; x < width; x += 2) dst[x] = odd[x];
                } else {
                    const auto* green = dst + shifts_[0][1].row * stride;
                    const auto* blue = dst + shifts_[0][2].row * stride;
                    const auto* odd_green = dst + shifts_[1][1].row * stride;
                    const auto* odd_blue = dst + shifts_[1][2].row * stride;

                    for (unsigned x = 0; x < width; x += 2) {
                        const auto i = 3u*x;
                        dst[i+1] = green[i+1]; dst[i+2] = blue[i+2];
                        if (x+1 < width) {
                            dst[i+3] = odd[i+3]; dst[i+4] = odd_green[i+4];
                            dst[i+5] = odd_blue[i+5];
                        }
                    }
                }
            } else {
                for (unsigned x = 0; x < width; ++x) {
                    const auto& shift = shifts_[(x + plan.raw_x0)&1u];
                    for (unsigned c = 0; c < channels; ++c) {
                        const auto i = static_cast<std::size_t>(x)*channels+c;
                        const auto* src = dst+shift[c].row*stride+i;
                        const unsigned f = shift[c].fraction;
                        dst[i] = !f ? *src : static_cast<std::uint8_t>(
                            ((kNativeCcdDpi-f)*(*src)+f*src[stride])/kNativeCcdDpi);
                    }
                }
            }

            // Measured Windows sliding average (not pair decimation) at
            // 900 dpi. At native X=1200 output keep the aligned samples.
            if (stagger && plan.requested < plan.x_dpi)
                for (std::size_t i = 0; i+channels < stride; ++i)
                    dst[i] = static_cast<std::uint8_t>((dst[i]+dst[i+channels])/2u);
        }
    }

    aligned_ = rows;

    // Y before X, exactly as in the whole-frame reduction. A destination
    // row is never later than its first source row. If two Y spans share
    // a source row, that row remains untouched until its last use.
    const std::size_t dest_stride = static_cast<std::size_t>(plan.output_width)*channels;
    while (presented_ < plan.output_lines && y_spans_[presented_].last < aligned_) {
        const auto& s = y_spans_[presented_];
        auto* src = raw.data()+s.first*stride;
        auto* dst = raw.data()+presented_*dest_stride;
        if (s.first != s.last)
            reduce_vertical_row(src, src, stride, s, plan.requested, plan.y_dpi, sum_);
        if (plan.x_dpi == plan.requested) {
            const auto* first = src + x_spans_.front().first * channels;
            if (dst != first) std::memmove(dst, first, dest_stride);
        } else {
            reduce_horizontal_row(src, dst, x_spans_, channels, plan.requested, plan.x_dpi);
        }
        ++presented_;
    }
    return presented_;
}

void pack_black_white_row(const std::uint8_t* gray, std::uint8_t* packed,
                          unsigned width, std::uint8_t threshold)
{
    // Read a complete group before writing to allow in-place compaction.
    for (unsigned x = 0; x < width; x += 8) {
        std::uint8_t bits = 0;
        for (unsigned bit = 0; bit < std::min(8u, width-x); ++bit)
            if (gray[x+bit] < threshold)
                bits = static_cast<std::uint8_t>(bits | (0x80u >> bit));
        *packed++ = bits;
    }
}

} // namespace opticbook4800
