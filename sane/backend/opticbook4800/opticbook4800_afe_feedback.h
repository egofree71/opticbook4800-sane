// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_AFE_FEEDBACK_H
#define BACKEND_OPTICBOOK4800_AFE_FEEDBACK_H

/**
 * @file
 * @brief AFE offset/gain feedback for RGB16 calibration at each sensor speed.
 *
 * Data-only: computes 9-bit AFE words from the five one-line reads. It has
 * no transport; ScanOwner validates and writes the words.
 */

#include "opticbook4800_scan_owner.h"

#include <array>
#include <cstdint>
#include <vector>

namespace opticbook4800 {

/**
 * @brief Two-point offset and single-point gain rule for RGB16 calibration.
 *
 * Derived (USB, RGB 300 dpi, and vendor configuration): replay of the five
 * one-line reads reproduces all 33 vendor AFE words (see VALIDATION.md).
 *
 *  - Offsets: mean of the ten shielded pixels 5..14 (`OPTICALBLACK=5,10`)
 *    at offset codes 0x080 and 0x0FF; the code is the smallest one whose
 *    extrapolated black level is not negative. This runs twice, at PGA
 *    code zero and again with the selected gains.
 *  - Before the dark frame each offset rises by floor(256 / slope)
 *    (`LINEDARK=0x100`); before the bright frame by a further
 *    floor(592 / slope) (`PIXELDARK=0x250`), slope in ADC units per code.
 *  - Gains: AD9826 PGA code bringing the brightest eight-pixel mean of
 *    the 2597-pixel line to full scale, truncated as in SANE Genesys.
 *
 * @warning The white statistic and any dependence of the bright-frame step
 * on the dark frame are not uniquely established. USB replay supports the
 * rule, not a unique analog model. Valid 6-bit gains and 9-bit offsets
 * limit the consequence of an incorrect estimate to exposure quality.
 *
 * Out-of-range results are clamped to the AFE limits and reported by
 * clamped(). Only offset limits and saturation at minimum gain block
 * calibration reuse; a gain ceiling alone does not invalidate the shading.
 * A measurement with no usable offset response, or an unlit
 * white line, has no defined result and fails; the owner then stops.
 *
 * Vendor configuration: Speed2 (600 dpi) uses OPTICALBLACK=8,20 and
 * PIXELDARK=0x150; Speed1 (1200 dpi) uses 16/40 and PIXELDARK=0x150.
 * Observed (USB): wide lines of 5194 and 10388 pixels, respectively.
 * USB replay at 600 dpi reproduces
 * the gains and first offsets exactly, later offsets within one code;
 * 1200-dpi RGB/gray replay also matches gains and offsets within one code
 * (see VALIDATION.md for the profile-specific validation).
 */
class RgbAfeFeedback final : public AfeFeedbackPolicy {
public:
    /** @brief Vendor sensor-speed constants used by the rule. */
    struct SpeedProfile {
        std::size_t black_first;   ///< OPTICALBLACK first pixel.
        std::size_t black_count;   ///< OPTICALBLACK pixel count.
        std::uint32_t line_dark;   ///< LINEDARK.
        std::uint32_t pixel_dark;  ///< PIXELDARK.
        std::size_t wide_pixels;   ///< Observed width of the third line.
    };
    /** @brief Selects the calibration geometry and feedback constants for the hardware profile. */
    explicit RgbAfeFeedback(ScanProfile area = ScanProfile::CAPTURED_CROP) noexcept;
    /** @copydoc AfeFeedbackPolicy::select_initial_words */
    bool select_initial_words(std::vector<AfeReferenceWord>& words) override;
    /** @copydoc AfeFeedbackPolicy::select_feedback_words */
    bool select_feedback_words(unsigned step, const std::vector<std::uint8_t>& raw,
                               std::vector<AfeReferenceWord>& words) override;
    /** @copydoc AfeFeedbackPolicy::select_dark_words */
    bool select_dark_words(std::vector<AfeReferenceWord>& words) override;
    /** @copydoc AfeFeedbackPolicy::select_bright_words */
    bool select_bright_words(std::vector<AfeReferenceWord>& words) override;

    /** True if any AFE limit was encountered during feedback. */
    bool clamped() const noexcept { return gain_limit_mask_ || has_quality_risk(); }
    /** True if saturation or an out-of-range offset may have clipped or reduced the usable signal range. */
    bool has_quality_risk() const noexcept { return offset_limit_mask_ || white_saturation_mask_; }
    /** RGB channel masks (bits 0..2), latched for the whole feedback sequence. */
    unsigned gain_limit_mask() const noexcept { return gain_limit_mask_; }
    unsigned offset_limit_mask() const noexcept { return offset_limit_mask_; }
    unsigned white_saturation_mask() const noexcept { return white_saturation_mask_; }
    /** Brightest eight-pixel mean at minimum gain, ADC units; zero before measurement. */
    const std::array<std::uint16_t, 3>& white_levels() const noexcept { return white_levels_; }
    bool failed() const noexcept { return stage_ == Stage::FAILED; }
    /** @brief Selected PGA codes per lane; valid after the third line. */
    const std::array<std::uint8_t, 3>& gains() const noexcept { return gains_; }
    /** Latest signed AFE offsets in RGB order; a negative offset sets AFE bit 8. */
    const std::array<int, 3>& offsets() const noexcept { return offsets_; }
    /** Final AFE registers 2..7 as USB words, valid after complete feedback. */
    std::array<std::uint16_t, 6> final_words() const noexcept;
    /** Optical-black sums at the lower offset setting (0x080), in RGB order. */
    const std::array<std::uint32_t, 3>& black_low() const noexcept { return low_; }
    /** @return Optical-black sums at the higher offset setting, in RGB order. */
    const std::array<std::uint32_t, 3>& black_high() const noexcept { return high_; }
    /** @brief Name of the next expected input (diagnostics only). */
    const char* stage_name() const noexcept
    {
        static const char* const names[] = {"INITIAL", "LINE0", "LINE1", "LINE2", "LINE3",
                                            "LINE4", "DARK", "BRIGHT", "DONE", "FAILED"};
        return names[static_cast<int>(stage_)];
    }

private:
    /** Next admissible input to the ordered feedback policy. */
    enum class Stage {
        INITIAL, LINE0, LINE1, LINE2, LINE3, LINE4, DARK, BRIGHT, DONE, FAILED
    };
    /** Latches the feedback policy in its terminal failed state and returns false. */
    bool fail() noexcept { stage_ = Stage::FAILED; return false; }
    /**
     * Sums each lane's configured black window from one exact narrow RGB16 line; false on wrong
     * byte count.
     */
    bool black_sums(const std::vector<std::uint8_t>& raw,
                    std::array<std::uint32_t, 3>& sums) const;
    /**
     * Extrapolates the three signed offset codes from the low/high black sums; false for
     * nonpositive response, records clamping.
     */
    bool solve_offsets();
    /**
     * Raises the codes for the requested ADC level using the measured slope; false for
     * nonpositive response, records upper clamping.
     */
    bool raise_offsets(std::uint32_t level);
    /** Appends three encoded offset words to the supplied vector without clearing it. */
    void append_offsets(std::vector<AfeReferenceWord>& words);

    SpeedProfile speed_;
    Stage stage_ = Stage::INITIAL;
    std::array<std::uint32_t, 3> low_{};   ///< Black sums at offset 0x080.
    std::array<std::uint32_t, 3> high_{};  ///< Black sums at offset 0x0FF.
    std::array<std::uint8_t, 3> gains_{};
    std::array<int, 3> offsets_{};
    std::array<std::uint16_t, 3> white_levels_{};
    unsigned gain_limit_mask_ = 0;
    unsigned offset_limit_mask_ = 0;
    unsigned white_saturation_mask_ = 0;
};

} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_AFE_FEEDBACK_H
