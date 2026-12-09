// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_SHADING_H
#define BACKEND_OPTICBOOK4800_SHADING_H

/**
 * @file
 * @brief USB-independent dark/bright shading calculations.
 *
 * Uses the 32/48-row three-lane calibration arithmetic described in
 * docs/IMAGE_PIPELINE.md and tests/reference/calibration_math.py. The session
 * supplies the calculated bytes to the shading uploader; no device I/O here.
 */

#include <cstddef>
#include <cstdint>
#include <vector>

namespace opticbook4800 {

/** Software allocation limit of the shading estimator, in raw pixels. */
constexpr std::uint32_t kCalibrationMaxWidthPixels = 10200;

// Observed (USB, dark/bright calibration): raw RGB16 row counts are
// independent of main-image mode and requested presentation resolution.
constexpr unsigned kDarkRows = 32;
constexpr unsigned kBrightRows = 48;
// Observed (USB; HARDWARE.md, Shading table format): 126 ordinary reference/gain
// records and two skipped positions per complete group. Images and the GL843
// layout support treating these as gaps; zeroed gaps await physical validation
// on the 4800. The record is two LE16 words; USB pads to 512 B.
constexpr unsigned kShadingOrdinaryPerBlock = 126;
constexpr unsigned kShadingExtraPerBlock = 2;
constexpr unsigned kShadingRecordsPerBlock = 128;
constexpr unsigned kShadingRecordBytes = 4;
constexpr unsigned kShadingAlignmentBytes = 512;

/** @brief Capture-backed widths allowed by the shared shading sequence/writer.
 *
 * This is narrower than the estimator's arithmetic domain. USB profile
 * authorization remains with the enclosing acquisition and bounded port.
 */
constexpr bool supported_shading_width(std::uint32_t width) noexcept
{
    return width == 1342 || width == 1452 || width == 2550 ||
           width == 1276 || width == 5100 || width == 850 || width == 10200;
}

/** Four-byte ordinary shading record, as observed in Windows USB uploads. */
struct ShadingRecord {
    std::uint16_t reference; ///< 16-bit dark reference, host representation.
    std::uint16_t gain;      ///< 16-bit gain word; first upload uses 0x2000.
};

/**
 * @brief Ordinary shading records before 126+2 USB transfer layout.
 *
 * Record order is pixel-major with three consecutive lanes per pixel.
 * The 126+2 block layout includes non-ordinary positions whose GL845
 * hardware meaning is unverified; they are modeled separately below.
 */
struct ShadingReference {
    std::uint32_t width_pixels = 0; ///< Raw calibration width, not output crop.
    std::vector<ShadingRecord> ordinary;
    std::size_t unclassified_slots = 0; ///< Two per complete group of 126 records.
};

/**
 * @brief Calculate the reference for the first (dark) shading upload.
 *
 * Observed (USB, 300 dpi): 32 rows of interleaved 3-lane unsigned 16-bit LE
 * samples. Each reference is the floor average of sorted ranks [8,24);
 * the first upload's gain word is 0x2000.
 *
 * @param raw_le Exactly width_pixels * 3 * 32 * 2 bytes, row-major.
 * @param width_pixels Positive width, at most kCalibrationMaxWidthPixels (software memory policy,
 *                     not a known scanner or ASIC hardware limit).
 * @return Ordinary 4-byte records in sensor-lane order, not upload-ready.
 * @throws std::invalid_argument On invalid geometry or byte count.
 * @warning No USB/AHB, motor, or analog calibration operation is performed.
 */
ShadingReference calculate_dark_shading(const std::vector<std::uint8_t>& raw_le,
                                               std::uint32_t width_pixels);

/**
 * @brief Calculate ordinary records for the second (bright) shading upload.
 *
 * Observed (USB, 300 dpi): 48 rows, 3 interleaved 16-bit LE lanes. The
 * original dark reference is retained; gain=floor(target[lane]*0x2000/white),
 * where white is the floor average of sorted ranks [24,40) and target is
 * 0x12000/0x12600/0x12f00 for R/G/B lane position respectively.
 *
 * @param raw_le Exactly dark.width_pixels * 3 * 48 * 2 bytes.
 * @param dark The result of the previous dark-calibration calculation.
 * @return Ordinary records only, without the unclassified 126+2 positions.
 * @throws std::invalid_argument On invalid data, zero white signal, gain
 *         overflow or incoherent dark-stage metadata.
 * @warning Saturation and zero-white fallback policies are not known. The
 *          captured 126+2 table positions must not be guessed for live AHB.
 */
ShadingReference calculate_bright_shading(const std::vector<std::uint8_t>& raw_le,
                                                 const ShadingReference& dark);

/** @brief Completed calibration stage supplying the matching raw rows. */
enum class ShadingStage { DARK, BRIGHT };

/**
 * @brief Reconstructed, padded Windows-format shading upload.
 *
 * The AHB header declares logical_bytes; Windows bulk OUT transfers exactly
 * bulk_bytes.size() bytes, padded with zero to the next 512-byte boundary.
 * Use only with the checked shading uploader and selected stage; a
 * reconstructed table does not establish a safe hardware state.
 */
struct ShadingUpload {
    std::uint32_t logical_bytes = 0;    ///< AHB-declared unpadded byte count.
    std::vector<std::uint8_t> bulk_bytes; ///< Actual payload including zero padding.
};

/** Logical and padded lengths for a packed RGB shading window. */
constexpr std::uint32_t shading_logical_size(unsigned width) noexcept
{
    return kShadingRecordBytes * (width * 3u + kShadingExtraPerBlock *
                                  (width * 3u / kShadingOrdinaryPerBlock));
}
constexpr std::uint32_t shading_padded_size(unsigned width) noexcept
{
    return (shading_logical_size(width) + kShadingAlignmentBytes - 1u) /
           kShadingAlignmentBytes * kShadingAlignmentBytes;
}

/** Extracts a main-scan window from an intact, full-width final table.
 * The ordinary records retain their values; new gap positions are zero.
 * A full-window request retains the original payload byte for byte.
 */
ShadingUpload crop_shading_upload(const ShadingUpload& full, unsigned full_width,
                                 unsigned x0, unsigned width);

/**
 * @brief Reconstruct the observed 126+2 shading payload without issuing USB I/O.
 *
 * Ordinary 4-byte records come from the previously verified dark/bright
 * arithmetic. The two skipped positions after each complete 126-record group
 * follow the confirmed Windows host-buffer pattern: in-range positions store
 * the respective stage's rank mean and a zero word; out-of-range positions
 * retain four bytes from the stage's last raw calibration row.
 *
 * @param raw_le Original 32-row DARK or 48-row BRIGHT sample bytes (LE).
 * @param reference Ordinary records calculated for that same stage.
 * @param stage Identifies the row count and which exceptional means to use.
 * @return Logical AHB length and padded bulk bytes, including exceptional slots.
 * @throws std::invalid_argument For inconsistent geometry, incomplete samples,
 *         or invalid stage/record metadata.
 * @warning Byte-for-byte reconstruction is not proof that the GL845 ignores
 *          exceptional slots or that uploading the table is safe.
 */
ShadingUpload reconstruct_shading_upload(
    const std::vector<std::uint8_t>& raw_le, const ShadingReference& reference,
    ShadingStage stage);

} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_SHADING_H
