// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/**
 * @file
 * @brief USB-free translation of the verified Windows dark/bright estimator.
 *
 * The ordinary records are computed separately for the two observed 300-dpi
 * calibration stages. The unknown 126+2 transfer positions are left out.
 */

#include "opticbook4800_shading.h"

#include <algorithm>
#include <array>
#include <stdexcept>

namespace opticbook4800 {
namespace {

// Observed (USB): pixel-major RGB16 calibration lanes.
constexpr std::size_t kLanesPerPixel = 3;
// Observed (USB): first-stage reference/gain words use a fixed gain.
constexpr std::uint16_t kFirstGain = 0x2000;
// Derived (IMAGE_PIPELINE.md, Dark and white shading equations): lane gain numerators,
// not measured analog targets; factorization is not unique.
constexpr std::array<std::uint32_t, 3> kLaneTargets = {{0x12000, 0x12600, 0x12f00}};

// Derived (calibration_math.py): average 16 ranked samples below the
// highest eight, excluding outliers at both ends (32/48 raw rows).
constexpr std::size_t kRankDiscardHigh = 8;
constexpr unsigned kRankMeanSamples = 16;

std::size_t checked_lanes(std::uint32_t width)
{
    if (width == 0 || width > kCalibrationMaxWidthPixels)
        throw std::invalid_argument("Unsupported calibration width");
    return static_cast<std::size_t>(width) * kLanesPerPixel;
}

void require_input_size(const std::vector<std::uint8_t>& bytes,
                        std::size_t lanes, std::size_t rows)
{
    if (bytes.size() != lanes * rows * 2)
        throw std::invalid_argument("Incomplete 16-bit calibration rows");
}

std::uint16_t ranked_mean(const std::vector<std::uint8_t>& bytes,
                          std::size_t lanes, std::size_t lane, std::size_t rows)
{
    std::array<std::uint16_t, kBrightRows> samples{};
    for (std::size_t row = 0; row < rows; ++row) {
        const std::size_t offset = (row * lanes + lane) * 2;

        // Observed (USB, 300 dpi): row-major, interleaved R/G/B, little-endian.
        samples[row] = static_cast<std::uint16_t>(bytes[offset] |
                       (static_cast<unsigned>(bytes[offset + 1]) << 8));
    }

    std::sort(samples.begin(), samples.begin() + rows);
    std::uint32_t total = 0;

    // Derived (calibration_math.py): discard highest 8, average previous 16.
    for (std::size_t rank = rows - (kRankDiscardHigh + kRankMeanSamples); rank < rows - kRankDiscardHigh; ++rank)
        total += samples[rank];
    return static_cast<std::uint16_t>(total / kRankMeanSamples);
}

std::size_t special_slots(std::size_t ordinary_count)
{
    // Derived (shading_layout.py): a trailing 8-byte gap exists even for
    // an exact multiple of 126 ordinary four-byte records.
    return kShadingExtraPerBlock * (ordinary_count / kShadingOrdinaryPerBlock);
}

} // namespace

ShadingReference calculate_dark_shading(const std::vector<std::uint8_t>& raw_le,
                                               std::uint32_t width_pixels)
{
    const std::size_t lanes = checked_lanes(width_pixels);
    require_input_size(raw_le, lanes, kDarkRows);
    ShadingReference result;
    result.width_pixels = width_pixels;
    result.unclassified_slots = special_slots(lanes);
    result.ordinary.reserve(lanes);
    for (std::size_t lane = 0; lane < lanes; ++lane)
        result.ordinary.push_back({ranked_mean(raw_le, lanes, lane, kDarkRows), kFirstGain});
    return result;
}

ShadingReference calculate_bright_shading(const std::vector<std::uint8_t>& raw_le,
                                                 const ShadingReference& dark)
{
    const std::size_t lanes = checked_lanes(dark.width_pixels);
    if (dark.ordinary.size() != lanes || dark.unclassified_slots != special_slots(lanes))
        throw std::invalid_argument("Incoherent dark calibration layout");
    require_input_size(raw_le, lanes, kBrightRows);
    for (const auto& record : dark.ordinary) {
        if (record.gain != kFirstGain)
            throw std::invalid_argument("Expected first-stage dark records");
    }

    ShadingReference result;
    result.width_pixels = dark.width_pixels;
    result.unclassified_slots = dark.unclassified_slots;
    result.ordinary.reserve(lanes);
    for (std::size_t lane = 0; lane < lanes; ++lane) {
        const std::uint16_t white = ranked_mean(raw_le, lanes, lane, kBrightRows);
        if (white == 0)
            throw std::invalid_argument("Unobserved zero white-calibration signal");
        // Derived (IMAGE_PIPELINE.md, Dark and white shading equations):
        // the gain factorization is supported, not uniquely proven by USB data.
        const std::uint64_t gain =
            (static_cast<std::uint64_t>(kLaneTargets[lane % kLanesPerPixel]) *
             kFirstGain) / white;
        if (gain > 65535)
            throw std::invalid_argument("Unobserved shading gain overflow");
        result.ordinary.push_back({dark.ordinary[lane].reference,
                                   static_cast<std::uint16_t>(gain)});
    }

    return result;
}


ShadingUpload reconstruct_shading_upload(
    const std::vector<std::uint8_t>& raw_le, const ShadingReference& reference,
    ShadingStage stage)
{
    const std::size_t lanes = checked_lanes(reference.width_pixels);
    if (stage != ShadingStage::DARK && stage != ShadingStage::BRIGHT)
        throw std::invalid_argument("Unknown shading calibration stage");
    const std::size_t rows = stage == ShadingStage::DARK ? kDarkRows : kBrightRows;
    require_input_size(raw_le, lanes, rows);
    if (reference.ordinary.size() != lanes ||
        reference.unclassified_slots != special_slots(lanes))
        throw std::invalid_argument("Incoherent shading reference layout");
    if (stage == ShadingStage::DARK) {
        for (const auto& record : reference.ordinary) {
            if (record.gain != kFirstGain)
                throw std::invalid_argument("Unexpected first-stage shading gain");
        }
    }

    // Derived (HARDWARE.md, Shading table format):
    // 126 ordinary records + 2 host-buffer positions per complete block.
    // The corresponding USB transfer is zero padded to 512 bytes.
    const std::size_t records = lanes + special_slots(lanes);
    const std::size_t logical_bytes = records * kShadingRecordBytes;

    ShadingUpload out;
    out.logical_bytes = static_cast<std::uint32_t>(logical_bytes);
    out.bulk_bytes.assign((logical_bytes + kShadingAlignmentBytes - 1) / kShadingAlignmentBytes * kShadingAlignmentBytes, 0);

    const std::size_t row_bytes = lanes * 2;
    const std::size_t last_row_offset = raw_le.size() - row_bytes;

    for (std::size_t pos = 0; pos < records; ++pos) {
        const std::size_t offset = pos * kShadingRecordBytes;
        if (pos % kShadingRecordsPerBlock < kShadingOrdinaryPerBlock) {
            const auto& record = reference.ordinary[pos - kShadingExtraPerBlock * (pos / kShadingRecordsPerBlock)];
            out.bulk_bytes[offset] = static_cast<std::uint8_t>(record.reference);
            out.bulk_bytes[offset + 1] = static_cast<std::uint8_t>(record.reference >> 8);
            out.bulk_bytes[offset + 2] = static_cast<std::uint8_t>(record.gain);
            out.bulk_bytes[offset + 3] = static_cast<std::uint8_t>(record.gain >> 8);
        } else if (pos < lanes) {
            // Observed (USB, 16 complete calibrations): both skipped slots
            // contain the flat stage mean at their *buffer* position, and 0.
            const std::uint16_t mean = ranked_mean(raw_le, lanes, pos, rows);
            out.bulk_bytes[offset] = static_cast<std::uint8_t>(mean);
            out.bulk_bytes[offset + 1] = static_cast<std::uint8_t>(mean >> 8);
        } else {
            // Observed (USB, HARDWARE.md): out-of-range positions retain
            // four bytes of the last row, not invented zeros.
            const std::size_t source = kShadingRecordBytes * (pos - lanes);
            if (source + kShadingRecordBytes > row_bytes)
                throw std::invalid_argument("Unresolved residual shading position");
            std::copy_n(raw_le.data() + last_row_offset + source, kShadingRecordBytes,
                        out.bulk_bytes.data() + offset);
        }
    }

    return out;
}

ShadingUpload crop_shading_upload(const ShadingUpload& full, unsigned full_width,
                                 unsigned x0, unsigned width)
{
    if (!supported_shading_width(full_width) || !width || x0 > full_width ||
        width > full_width - x0 || full.logical_bytes != shading_logical_size(full_width) ||
        full.bulk_bytes.size() != shading_padded_size(full_width))
        throw std::invalid_argument("Invalid shading window or full table");
    if (!x0 && width == full_width) return full;
    ShadingUpload result;
    result.logical_bytes = shading_logical_size(width);
    result.bulk_bytes.resize(shading_padded_size(width), 0);
    const auto offset = [](unsigned lane) {
        return kShadingRecordBytes * (lane + kShadingExtraPerBlock *
                                       (lane / kShadingOrdinaryPerBlock));
    };
    // Derived from the window-relative indexing in W1a/W3, and the GL843
    // 252/256-word layout: copy ordinary coefficients, not the old gaps.
    for (unsigned lane = 0; lane < width * 3u; ++lane)
        std::copy_n(full.bulk_bytes.data() + offset(3u * x0 + lane), kShadingRecordBytes,
                    result.bulk_bytes.data() + offset(lane));
    return result;
}

} // namespace opticbook4800
