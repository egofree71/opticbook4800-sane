// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Synthetic regressions for the RGB 300-dpi AFE feedback rule.
 *
 * Numbers are constructed, not captured. The comparison with the private
 * Windows capture is the optional test in tests/test_scan_path.py.
 */
#include "../../sane/backend/opticbook4800/opticbook4800_afe_feedback.h"

#include <cstdio>
#include <stdexcept>

using namespace opticbook4800;

namespace {

void check(bool ok, const char* message)
{
    if (!ok) throw std::runtime_error(message);
}

/** One line; every pixel of a lane holds the same value. */
std::vector<std::uint8_t> flat_line(std::size_t pixels, unsigned r, unsigned g, unsigned b)
{
    std::vector<std::uint8_t> raw(pixels * 6);
    const unsigned lanes[3] = {r, g, b};
    for (std::size_t pixel = 0; pixel < pixels; ++pixel)
        for (unsigned lane = 0; lane < 3; ++lane) {
            raw[pixel * 6 + lane * 2] = static_cast<std::uint8_t>(lanes[lane]);
            raw[pixel * 6 + lane * 2 + 1] = static_cast<std::uint8_t>(lanes[lane] >> 8);
        }
    return raw;
}

bool same(const std::vector<AfeReferenceWord>& words,
          std::initializer_list<AfeReferenceWord> expected)
{
    if (words.size() != expected.size()) return false;
    std::size_t i = 0;
    for (const auto& word : expected) {
        if (words[i].address != word.address || words[i].value != word.value) return false;
        ++i;
    }
    return true;
}

void test_nominal_sequence()
{
    RgbAfeFeedback feedback;
    std::vector<AfeReferenceWord> words;
    check(feedback.select_initial_words(words) &&
          same(words, {{2, 0}, {3, 0}, {4, 0}, {5, 0x80}, {6, 0x80}, {7, 0x80}}),
          "Initial words differ");
    // Black response of 100 ADC units per offset code, with level 0 at
    // codes +0.6, +9.4, -8.6: the smallest non-negative offsets are
    // +1, +10 and -8 (0x108 in sign-magnitude).
    check(feedback.select_feedback_words(0, flat_line(512, 12740, 11860, 13660), words) &&
          same(words, {{5, 0xff}, {6, 0xff}, {7, 0xff}}), "High-probe words differ");
    check(feedback.select_feedback_words(1, flat_line(512, 25440, 24560, 26360), words) &&
          same(words, {{5, 0x001}, {6, 0x00a}, {7, 0x108}, {2, 0}, {3, 0}, {4, 0}}),
          "First solved offsets differ");
    // White level at gain code 0. Datasheet (AD9826): gain is
    // 378 / (378 - 5 code), so x3 needs code 50.4 and x1.09 code 6.4; both
    // truncate. 10923 needs just under x6, the last code below the maximum.
    check(feedback.select_feedback_words(2, flat_line(2597, 21845, 10923, 60000), words) &&
          words.size() == 6 && words[0].address == 2 && words[1].address == 3 &&
          words[2].address == 4 && words[3].value == 0x80 && words[5].value == 0x80,
          "Gain words malformed");
    const auto gains = feedback.gains();
    check(gains[0] == 50 && gains[1] == 62 && gains[2] == 6 && !feedback.clamped(),
          "Gain codes differ");
    for (unsigned lane = 0; lane < 3; ++lane)
        check(words[lane].value == gains[lane], "Gain word differs from the selection");
    check(feedback.select_feedback_words(3, flat_line(512, 12740, 11860, 13660), words) &&
          same(words, {{5, 0xff}, {6, 0xff}, {7, 0xff}}), "Second high probe differs");
    check(feedback.select_feedback_words(4, flat_line(512, 25440, 24560, 26360), words) &&
          same(words, {{5, 0x001}, {6, 0x00a}, {7, 0x108}}), "Second offsets differ");
    // Dark target 0x100 and bright target 0x250 at 100 units per code:
    // +2 codes, then +5 more.
    check(feedback.select_dark_words(words) &&
          same(words, {{5, 0x003}, {6, 0x00c}, {7, 0x106}}), "Dark offsets differ");
    check(feedback.select_bright_words(words) &&
          same(words, {{5, 0x008}, {6, 0x011}, {7, 0x101}}), "Bright offsets differ");
    check(!feedback.failed() && !feedback.clamped() && !feedback.has_quality_risk() &&
          feedback.white_levels() == std::array<std::uint16_t, 3>{{21845, 10923, 60000}},
          "Nominal run flagged or white peaks differ");
    check(!feedback.select_bright_words(words) && feedback.failed() && words.empty(),
          "Feedback reusable after completion");
}

void test_limit_diagnostics()
{
    // Synthetic lines with independent white and offset limits in selected lanes.
    for (unsigned variant = 0; variant < 5; ++variant) {
        RgbAfeFeedback feedback;
        std::vector<AfeReferenceWord> words;
        const bool early_offset = variant == 2;
        const bool late_offset = variant == 3;
        const bool raise_limit = variant == 4;
        check(feedback.select_initial_words(words) &&
              feedback.select_feedback_words(0, flat_line(512, 12740, 11860,
                  early_offset ? 60000 : 13660), words) &&
              feedback.select_feedback_words(1, flat_line(512, 25440, 24560,
                  early_offset ? 60100 : 26360), words), "First probes failed");
        check(feedback.select_feedback_words(2, flat_line(2597, 9000,
                  variant == 1 ? 65535 : 20000, 10000), words) &&
              feedback.gains()[0] == 63 && feedback.gains()[2] == 63 &&
              feedback.white_levels()[0] == 9000 && feedback.white_levels()[2] == 10000,
              "Gain-limited white measurement differs");
        check(feedback.select_feedback_words(3, flat_line(512,
                  late_offset ? 60000 : 12740, raise_limit ? 1 : 11860, 13660), words) &&
              feedback.select_feedback_words(4, flat_line(512,
                  late_offset ? 60100 : 25440, raise_limit ? 128 : 24560, 26360), words) &&
              feedback.select_dark_words(words) && feedback.select_bright_words(words),
              "Second probes or final offsets failed");
        const unsigned expected_offset = early_offset ? 4u : late_offset ? 1u : raise_limit ? 2u : 0u;
        check(feedback.clamped() && !feedback.failed() && feedback.gain_limit_mask() == 5 &&
              feedback.white_saturation_mask() == (variant == 1 ? 2u : 0u) &&
              feedback.offset_limit_mask() == expected_offset &&
              feedback.has_quality_risk() == (variant != 0),
              "Independent AFE limit causes or latched quality-risk decision differ");
    }
}

void test_refusals()
{
    std::vector<AfeReferenceWord> words;
    {
        RgbAfeFeedback feedback;
        check(!feedback.select_feedback_words(0, flat_line(512, 1, 1, 1), words) &&
              feedback.failed(), "Line accepted before the initial words");
        check(!feedback.select_initial_words(words), "Failed policy reusable");
    }
    {
        RgbAfeFeedback feedback;
        check(feedback.select_initial_words(words) &&
              !feedback.select_feedback_words(1, flat_line(512, 1, 1, 1), words) &&
              words.empty(), "Out-of-order step accepted");
    }
    {
        RgbAfeFeedback feedback;
        check(feedback.select_initial_words(words) &&
              !feedback.select_feedback_words(0, flat_line(511, 1, 1, 1), words),
              "Wrong line size accepted");
    }
    {
        // Offsets without effect: nothing to extrapolate, nothing written.
        RgbAfeFeedback feedback;
        check(feedback.select_initial_words(words) &&
              feedback.select_feedback_words(0, flat_line(512, 500, 500, 500), words) &&
              !feedback.select_feedback_words(1, flat_line(512, 500, 500, 500), words) &&
              words.empty() && feedback.failed(), "Flat black response accepted");
    }
    {
        // An unlit white line defines no gain.
        RgbAfeFeedback feedback;
        check(feedback.select_initial_words(words) &&
              feedback.select_feedback_words(0, flat_line(512, 100, 100, 100), words) &&
              feedback.select_feedback_words(1, flat_line(512, 200, 200, 200), words) &&
              !feedback.select_feedback_words(2, flat_line(2597, 0, 0, 0), words) &&
              feedback.failed(), "Unlit white line accepted");
    }
    {
        // Out-of-range results are clamped to the AFE range and flagged.
        RgbAfeFeedback feedback;
        check(feedback.select_initial_words(words) &&
              feedback.select_feedback_words(0, flat_line(512, 60000, 60000, 60000), words) &&
              feedback.select_feedback_words(1, flat_line(512, 60100, 60100, 60100), words) &&
              feedback.clamped() && words[0].value == 0x1ff,
              "Out-of-range offset not clamped");
        check(feedback.select_feedback_words(2, flat_line(2597, 100, 65535, 30000), words) &&
              words[0].value == 63 && words[1].value == 0, "Gain limits not clamped");
    }
}

} // namespace

int main()
{
    try {
        test_nominal_sequence();
        test_limit_diagnostics();
        test_refusals();
    } catch (const std::exception& error) {
        std::fprintf(stderr, "FAILED: %s\n", error.what());
        return 1;
    }
    std::puts("OPTICBOOK4800_AFE_FEEDBACK_OK");
    return 0;
}
