// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Offline fake-session checks for the concrete RGB pre-AFE owner.
 */
#include "../../sane/backend/opticbook4800/opticbook4800_scan_owner.h"
#include "scan_plan_fixture.h"
#include "../../sane/backend/opticbook4800/opticbook4800_scan_session_reference.h"
#include "../../sane/backend/opticbook4800/opticbook4800_e1_profile.h"
#include "opticbook4800_afe_reference.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <stdexcept>
#include <vector>

using namespace opticbook4800;

void check(bool ok, const char* message)
{
    if (!ok) throw std::runtime_error(message);
}

struct FakeSession final : ScanOwnerPort, AfeFeedbackPolicy {
    std::array<std::uint8_t, 256> registers{};
    std::vector<std::uint8_t> sensor_written;
    unsigned timing_calls = 0;
    unsigned afe_calls = 0;
    unsigned powered_calls = 0;
    unsigned sensor_calls = 0;
    unsigned controls_calls = 0;
    unsigned feedback_calls = 0;
    bool refuse_controls = false;
    bool ignored_controls = false;
    bool refuse_feedback = false;
    bool corrupt_feedback_controls = false;
    bool invalid_feedback_address = false;
    bool invalid_feedback_value = false;
    bool excessive_feedback_words = false;
    std::array<unsigned, 5> feedback_batch_sizes{{1, 1, 1, 1, 1}};
    bool short_feedback_write = false;
    bool corrupt_after_feedback_write = false;
    std::vector<std::array<std::uint8_t, 6>> afe_batches;
    unsigned reads = 0;
    unsigned fail_read_at = 0;
    bool short_sensor_write = false;
    bool ignored_sensor_write = false;
    bool refuse_powered = false;
    bool wrong_powered_state = false;
    bool wrong_powered_motor_steps = false;
    bool missing_status = false;
    unsigned position_calls = 0;
    unsigned main_prep_calls = 0;
    unsigned main_start_calls = 0;
    unsigned home_calls = 0;
    bool refuse_position = false;
    bool wrong_position_state = false;
    bool wrong_position_motor = false;
    bool refuse_main_prep = false;
    bool corrupt_main_prep = false;
    bool corrupt_main_prep_motor = false;
    bool shift_main_prep_gpio_pins = false;
    bool refuse_main_start = false;
    bool corrupt_main_start = false;
    bool refuse_home = false;
    bool corrupt_home = false;
    unsigned feed_calls = 0;
    unsigned line_calls = 0;
    unsigned clear_calls = 0;
    unsigned rest_calls = 0;
    unsigned initial_calls = 0;
    unsigned stage_feedback_calls = 0;
    bool refuse_feed = false;
    bool feed_still_home = false;
    bool feed_still_moving = false;
    bool refuse_line = false;
    bool line_corrupts_controls = false;
    bool refuse_initial_words = false;
    bool refuse_stage_words = false;
    bool refuse_clear = false;
    bool refuse_rest = false;
    bool ignored_rest = false;

    bool write_reg01(std::uint8_t) override { return false; }
    bool write_reg0f_one() override { return false; }
    bool read_reg01(std::uint8_t& value) override { return read_register(0x01, value); }
    int send_calibration_read(const std::uint8_t*, unsigned, unsigned) override { return -1; }
    ChunkRead receive_calibration(std::uint8_t*, std::size_t, unsigned) override { return {ChunkStatus::FAILED, 0}; }
    int send_shading_header(const std::uint8_t*, unsigned, unsigned) override { return -1; }
    int send_shading_bulk(const std::uint8_t*, std::size_t, unsigned) override { return -1; }
    bool read_upload_status(std::uint8_t&) override { return false; }
    void pause_ms(unsigned) override {}

    FakeSession()
    {
        for (const auto& entry : kE1RegisterProfile)
            registers[entry.address] = entry.value;
        // Synthetic READY E1 after corrected SDRAM refresh initialization.
        // The profile itself predates the separately guarded A2 write.
        registers[0xa2] = 0x0f;
        // Synthetic cold-E1 status (not a real physical status sample).
        registers[0xab] = registers[0xac] = 0;
        registers[0x40] = 0xf0;
        registers[0x41] = 0xd8;
    }

    bool read_register(std::uint8_t address, std::uint8_t& out) override
    {
        if (++reads == fail_read_at) return false;
        out = registers[address];
        return true;
    }
    bool read_motor_status(MotorAuditStatus& out) override
    {
        if (missing_status) return false;
        out = {};
        out.reg01 = registers[0x01];
        out.reg02 = registers[0x02];
        out.reg40 = registers[0x40];
        out.reg41 = registers[0x41];
        return true;
    }
    int write_timing_pairs(const std::uint8_t* pairs, unsigned length) override
    {
        ++timing_calls;
        for (unsigned i = 0; i < length; i += 2)
            registers[pairs[i]] = pairs[i + 1];
        return static_cast<int>(length);
    }
    int send_afe_batch(const std::uint8_t* pairs, unsigned length,
                       unsigned timeout_ms) override
    {
        check(pairs != nullptr && length == 6 && timeout_ms == 2000,
              "Unbounded AFE batch");
        ++afe_calls;
        afe_batches.push_back({{pairs[0], pairs[1], pairs[2], pairs[3],
                                pairs[4], pairs[5]}});
        if (afe_calls > 8 && corrupt_after_feedback_write)
            registers[0x02] = 0x78;
        return afe_calls > 8 && short_feedback_write ? 4 : 6;
    }
    int write_sensor_pairs(const std::uint8_t* pairs, unsigned length) override
    {
        ++sensor_calls;
        sensor_written.assign(pairs, pairs + length);
        check(length > 0 && length <= 24 && length % 2 == 0,
              "Unbounded sensor batch");
        constexpr std::array<std::uint8_t, 12> allowed{{
            0x16, 0x18, 0x1a, 0x1d, 0x58, 0x59,
            0x70, 0x71, 0x72, 0x73, 0x76, 0x79
        }};
        const auto expected = make_windows300_rgb_session_reference(kE1RegisterProfile);
        for (unsigned i = 0; i < length; i += 2) {
            const auto address = pairs[i];
            check(std::find(allowed.begin(), allowed.end(), address) != allowed.end(),
                  "Unapproved sensor address");
            bool matches_capture = false;
            for (const auto& entry : expected)
                if (entry.address == address && entry.value == pairs[i + 1])
                    matches_capture = true;
            check(matches_capture, "Wrong Windows sensor value");
            if (!ignored_sensor_write && !short_sensor_write)
                registers[address] = pairs[i + 1];
        }
        return short_sensor_write ? static_cast<int>(length - 2) :
                                    static_cast<int>(length);
    }
    bool enter_calibration_controls(ScanCalibrationControls controls) override
    {
        ++controls_calls;
        if (refuse_controls) return false;
        if (ignored_controls) return true;
        registers[0x01] =
            controls == ScanCalibrationControls::BRIGHT ? 0x22 : 0x02;
        registers[0x02] =
            controls == ScanCalibrationControls::BRIGHT ? 0x10 : 0x00;
        registers[0x03] =
            controls == ScanCalibrationControls::DARK ? 0x00 : 0x10;
        registers[0x04] = 0x62;
        registers[0x05] = 0x40;
        // Observed: the calibration batches restore FWDSTEP/BWDSTEP 01/01.
        registers[0x22] = registers[0x23] = 0x01;
        return true;
    }
    bool feed_to_calibration_position() override
    {
        ++feed_calls;
        if (refuse_feed) return false;
        // Resulting state only: powered, away from HOME, motor inactive.
        registers[0x02] = 0x18;
        registers[0x40] = feed_still_moving ? 0x73 : 0x70;
        registers[0x41] = feed_still_home ? 0xfc : 0xf4;
        return true;
    }
    bool prepare_calibration_line(unsigned step) override
    {
        check(step == line_calls && step < 5, "Calibration line out of order");
        ++line_calls;
        if (refuse_line) return false;
        if (line_corrupts_controls) registers[0x02] = 0x10;
        return true;
    }
    bool clear_main_scan_enable() override
    {
        ++clear_calls;
        if (refuse_clear) return false;
        registers[0x01] = 0x22;
        registers[0x03] = 0x00;
        return true;
    }
    bool rest_after_home() override
    {
        ++rest_calls;
        if (refuse_rest) return false;
        if (!ignored_rest) registers[0x02] = 0x48;
        return true;
    }
    bool select_initial_words(std::vector<AfeReferenceWord>& words) override
    {
        ++initial_calls;
        words.clear();
        return !refuse_initial_words;
    }
    bool select_dark_words(std::vector<AfeReferenceWord>& words) override
    {
        ++stage_feedback_calls;
        words.clear();
        return !refuse_stage_words;
    }
    bool select_bright_words(std::vector<AfeReferenceWord>& words) override
    {
        ++stage_feedback_calls;
        words.clear();
        return !refuse_stage_words;
    }
    bool select_feedback_words(
        unsigned step, const std::vector<std::uint8_t>& raw,
        std::vector<AfeReferenceWord>& words) override
    {
        check(step < 5 && raw.size() ==
                  static_cast<std::size_t>(
                      preliminary_width(ScanProfile::CAPTURED_CROP, step)) * 6,
              "Wrong AFE feedback input");
        ++feedback_calls;
        if (refuse_feedback) return false;
        if (corrupt_feedback_controls) registers[0x02] = 0x78;
        // Synthetic selector, NOT a reconstruction of the unknown Windows
        // AFE feedback algorithm. Values simply exercise the checked writer.
        const auto word = kMainStart300RgbAfe[2 + step];
        words.assign(excessive_feedback_words ? 34 : feedback_batch_sizes[step], word);
        if (words.empty()) return true;
        if (invalid_feedback_address) words.back().address = 8;
        if (invalid_feedback_value) words.back().value = 0x0200;
        return true;
    }
    bool enter_powered_calibration_session() override
    {
        ++powered_calls;
        if (refuse_powered) return false;
        // Simulate the *resulting state*, NOT real USB ordering, power or GPIO.
        registers[0x02] = 0x78;
        registers[0x03] = 0x10;
        registers[0x22] = wrong_powered_motor_steps ? 0x01 : 0x80;
        registers[0x23] = 0x80;
        // REG6C is pin-level readback (not output latch); Windows observed
        // 0xDF after writing 0x01. Corrupt a readable direction register
        // instead when testing powered-state rejection.
        registers[0x6c] = 0xdf;
        registers[0x6e] = wrong_powered_state ? 0x00 : 0x2d;
        return true;
    }
    bool position_calibrated_head() override
    {
        ++position_calls;
        if (refuse_position) return false;
        // Synthetic result only. No inferred mechanical trajectory or writes.
        registers[0x01] = 0x22;
        registers[0x02] = 0x30;
        registers[0x40] = wrong_position_state ? 0x71 : 0x70;
        registers[0x41] = 0xc4;
        // Synthetic *post-position* motor/GPIO state. No hardware sequence.
        for (const auto& entry : kMainStart300Common) {
            constexpr std::array<std::uint8_t, 8> motor{{
                0x21, 0x22, 0x23, 0x6a, 0x6b, 0x6c, 0x6e, 0x80
            }};
            if (std::find(motor.begin(), motor.end(), entry.address) != motor.end())
                registers[entry.address] = entry.value;
        }
        // Windows physical readback after a 0x01 GPIO output-latch write
        // was 0xDF, not 0x01 (GL845 pin-level semantics).
        registers[0x6c] = 0xdf;
        if (wrong_position_motor) registers[0x80] ^= 1;
        return true;
    }
    bool stage_main_image_registers() override
    {
        ++main_prep_calls;
        if (refuse_main_prep) return false;
        // Only emulate an already-authorized resulting register bank.
        // The real ordered write policy has not been implemented.
        for (const auto& entry : kMainStart300Common) {
            constexpr std::array<std::uint8_t, 10> motor{{
                0x01, 0x02, 0x21, 0x22, 0x23, 0x6a, 0x6b, 0x6c, 0x6e, 0x80
            }};
            if (std::find(motor.begin(), motor.end(), entry.address) == motor.end())
                registers[entry.address] = entry.value;
        }
        for (const auto& entry : kMainStart300Rgb)
            registers[entry.address] = entry.value;
        if (corrupt_main_prep) registers[0x35] ^= 1;
        if (corrupt_main_prep_motor) registers[0x80] ^= 1;
        if (shift_main_prep_gpio_pins) registers[0x6c] ^= 1;
        return true;
    }
    bool trigger_main_image() override
    {
        ++main_start_calls;
        if (refuse_main_start) return false;
        registers[0x01] = corrupt_main_start ? 0x22 : 0x23;
        return true;
    }
    bool await_passive_home_idle() override
    {
        ++home_calls;
        if (refuse_home) return false;
        registers[0x01] = 0x22;
        registers[0x40] = 0xf0;
        registers[0x41] = corrupt_home ? 0xd9 : 0xd8;
        return true;
    }
};

void prepare_timing(ScanSetup& setup,
                    ScanOwner& owner)
{
    check(owner.verify_or_prepare_idle_e1(), "E1 verification failed");
    check(setup.prepare_timing(), "Existing bounded timing step failed");
}

void happy_path()
{
    FakeSession fake;
    ScanSetup setup(fake, fake);
    ScanOwner owner(fake, setup, fake, captured_rgb_plan());
    check(!owner.prepare_powered_calibration_session() &&
          fake.powered_calls == 0, "Out-of-order power request must not call port");
    // The blocked out-of-order call is harmless and does not change phase;
    // start again with a fresh instance for the valid one-shot lifecycle.
    FakeSession session;
    ScanSetup second_setup(session, session);
    ScanOwner second_owner(session, second_setup, session, captured_rgb_plan());
    prepare_timing(second_setup, second_owner);
    check(second_owner.configure_sensor_afe_buffers(), "Sensor step failed");
    check(session.registers[0x22] == 0x01 && session.registers[0x23] == 0x01,
          "Motor step timing changed before motion interlock");
    for (unsigned i = 0; i < session.sensor_written.size(); i += 2)
        check(session.sensor_written[i] != 0x22 && session.sensor_written[i] != 0x23,
              "Motor step registers leaked into sensor batch");
    check(second_owner.phase() == ScanOwnerPhase::SENSOR_READY &&
          session.sensor_calls == 1 && session.timing_calls == 3 &&
          second_owner.write_attempted(), "Expected bounded sensor staging");
    check(second_owner.prepare_powered_calibration_session(), "Powered state check failed");
    check(second_owner.phase() == ScanOwnerPhase::POWERED_READY &&
          session.powered_calls == 1, "Expected one controlled power boundary");
    check(second_setup.initialize_afe() && session.afe_calls == 8,
          "Existing AFE setup cannot run from the real owner state");
    // Exercise this exact owner through CalibrationActions's vtable.
    // The synthetic port simulates target states, not ordered USB writes.
    CalibrationActions& workflow_owner = second_owner;
    for (unsigned step = 0; step < 5; ++step) {
        const auto width = preliminary_width(ScanProfile::CAPTURED_CROP, step);
        check(workflow_owner.prepare_preliminary(step, width),
              "Captured preliminary control state rejected");
        check(workflow_owner.finish_preliminary(
                  step, std::vector<std::uint8_t>(width * 6, 0)),
              "Captured preliminary feedback handoff rejected");
    }
    check(workflow_owner.prepare_dark(1342), "Dark control transition failed");
    check(workflow_owner.prepare_bright(1342), "DVDSET bright transition failed");
    check(session.controls_calls == 3 && session.feedback_calls == 5 &&
          session.afe_calls == 13 && second_owner.feedback_writes() == 5 &&
          session.afe_batches[8] == std::array<std::uint8_t, 6>{{
              0x51, 0x02, 0x3a, 0x00, 0x3b, 0x38}} &&
          session.afe_batches[11] == std::array<std::uint8_t, 6>{{
              0x51, 0x05, 0x3a, 0x01, 0x3b, 0x05}} &&
          session.afe_batches[12] == std::array<std::uint8_t, 6>{{
              0x51, 0x06, 0x3a, 0x00, 0x3b, 0x0d}} &&
          second_owner.phase() == ScanOwnerPhase::POWERED_READY,
          "Calibration controls must be bounded and ordered");
    check(second_owner.position_after_calibration() &&
          second_owner.phase() == ScanOwnerPhase::POSITIONED &&
          session.position_calls == 1, "Positioned state rejected");
    check(second_owner.prepare_main_image() &&
          second_owner.phase() == ScanOwnerPhase::MAIN_READY &&
          session.main_prep_calls == 1, "Bounded main preparation rejected");
    check(second_owner.start_main_image() &&
          second_owner.phase() == ScanOwnerPhase::MAIN_STARTED &&
          session.main_start_calls == 1, "Bounded main start rejected");
    check(second_owner.finish_main_image() &&
          second_owner.phase() == ScanOwnerPhase::IMAGE_COMPLETE &&
          session.home_calls == 0 && second_owner.confirm_home_idle_and_rest() &&
          second_owner.phase() == ScanOwnerPhase::HOME_CONFIRMED &&
          session.home_calls == 1, "Passive HOME check rejected");
    check(!second_owner.finish_main_image() &&
          !second_owner.start_main_image() &&
          session.home_calls == 1 && session.main_start_calls == 1,
          "Completed owner must be single-use");
}

void negative_cases()
{
    {
        FakeSession fake;
        // Physically observed old-E1 A2=0x00 must fail closed before writes.
        fake.registers[0xa2] = 0x00;
        ScanSetup setup(fake, fake);
        ScanOwner owner(fake, setup, fake, captured_rgb_plan());
        check(!owner.verify_or_prepare_idle_e1() &&
              fake.timing_calls == 0 && fake.sensor_calls == 0 &&
              fake.powered_calls == 0 && owner.phase() == ScanOwnerPhase::FAILED,
              "Old SDRAM refresh state accepted as corrected E1");
    }
    {
        FakeSession fake;
        fake.registers[0x6c] = 0xf7; // Synthetic live GPIO pins, not E1 output latch.
        ScanSetup setup(fake, fake);
        ScanOwner owner(fake, setup, fake, captured_rgb_plan());
        check(owner.verify_or_prepare_idle_e1(),
              "Pin-level GPIO readback must not be equated to E1 output latch");
    }
    {
        FakeSession fake;
        fake.registers[0xab] = 0x01;
        ScanSetup setup(fake, fake);
        ScanOwner owner(fake, setup, fake, captured_rgb_plan());
        check(!owner.verify_or_prepare_idle_e1() && fake.sensor_calls == 0 &&
              fake.powered_calls == 0 && owner.phase() == ScanOwnerPhase::FAILED,
              "Unexpected E1 safety register should block everything");
    }
    {
        FakeSession fake;
        fake.registers[0x6e] = 0x00;
        ScanSetup setup(fake, fake);
        ScanOwner owner(fake, setup, fake, captured_rgb_plan());
        check(!owner.verify_or_prepare_idle_e1() && fake.sensor_calls == 0,
              "Wrong initial GPIO direction must block before sensor writes");
    }
    {
        FakeSession fake;
        ScanSetup setup(fake, fake);
        ScanOwner owner(fake, setup, fake, captured_rgb_plan());
        check(owner.verify_or_prepare_idle_e1() &&
              !owner.configure_sensor_afe_buffers() && fake.sensor_calls == 0,
              "Cannot configure sensor before existing timing stage");
    }
    {
        FakeSession fake;
        ScanSetup setup(fake, fake);
        ScanOwner owner(fake, setup, fake, captured_rgb_plan());
        prepare_timing(setup, owner);
        fake.registers[0x18] = 0xee;
        check(!owner.configure_sensor_afe_buffers() && fake.sensor_calls == 0,
              "Unknown initial sensor state must block before I/O");
    }
    for (int mode = 0; mode != 2; ++mode) {
        FakeSession fake;
        ScanSetup setup(fake, fake);
        ScanOwner owner(fake, setup, fake, captured_rgb_plan());
        prepare_timing(setup, owner);
        fake.short_sensor_write = mode == 0;
        fake.ignored_sensor_write = mode == 1;
        check(!owner.configure_sensor_afe_buffers() &&
              !owner.configure_sensor_afe_buffers() &&
              owner.phase() == ScanOwnerPhase::FAILED &&
              fake.sensor_calls == 1 && fake.powered_calls == 0,
              "Failed/uncertain sensor write must latch without retry");
    }
    for (int mode = 0; mode != 3; ++mode) {
        FakeSession fake;
        ScanSetup setup(fake, fake);
        ScanOwner owner(fake, setup, fake, captured_rgb_plan());
        prepare_timing(setup, owner);
        check(owner.configure_sensor_afe_buffers(), "Sensor precondition failed");
        fake.refuse_powered = mode == 0;
        fake.wrong_powered_state = mode == 1;
        if (mode == 2) fake.missing_status = true;
        check(!owner.prepare_powered_calibration_session() &&
              !owner.prepare_powered_calibration_session() &&
              owner.phase() == ScanOwnerPhase::FAILED &&
              fake.powered_calls <= 1 && fake.afe_calls == 0,
              "Powered entry failure must not retry or write AFE");
    }
    {
        FakeSession fake;
        ScanSetup setup(fake, fake);
        ScanOwner owner(fake, setup, fake, captured_rgb_plan());
        prepare_timing(setup, owner);
        check(owner.configure_sensor_afe_buffers(), "Sensor step failed");
        fake.registers[0x6e] = 0x00;
        check(!owner.prepare_powered_calibration_session() &&
              fake.powered_calls == 0, "Unknown GPIO direction must block pre-power");
    }
    {
        FakeSession fake;
        ScanSetup setup(fake, fake);
        ScanOwner owner(fake, setup, fake, captured_rgb_plan());
        prepare_timing(setup, owner);
        check(owner.configure_sensor_afe_buffers() &&
              owner.prepare_powered_calibration_session() &&
              setup.initialize_afe(), "Calibration precondition failed");
        check(!owner.prepare_preliminary(0, 1452) && fake.controls_calls == 0 &&
              owner.phase() == ScanOwnerPhase::FAILED,
              "Wrong RGB window must latch before motor stage");
    }
    for (int mode = 0; mode != 3; ++mode) {
        FakeSession fake;
        ScanSetup setup(fake, fake);
        ScanOwner owner(fake, setup, fake, captured_rgb_plan());
        prepare_timing(setup, owner);
        check(owner.configure_sensor_afe_buffers() &&
              owner.prepare_powered_calibration_session() &&
              setup.initialize_afe(), "Calibration precondition failed");
        fake.refuse_controls = mode == 0;
        fake.ignored_controls = mode == 1;
        if (mode == 2) fake.missing_status = true;
        check(!owner.prepare_preliminary(0, 512) &&
              !owner.prepare_preliminary(0, 512) &&
              owner.phase() == ScanOwnerPhase::FAILED &&
              fake.controls_calls == (mode == 2 ? 0u : 1u) &&
              fake.feedback_calls == 0,
              "Calibration control failure must latch without retry");
    }
    for (int mode = 0; mode != 3; ++mode) {
        FakeSession fake;
        ScanSetup setup(fake, fake);
        ScanOwner owner(fake, setup, fake, captured_rgb_plan());
        prepare_timing(setup, owner);
        check(owner.configure_sensor_afe_buffers() &&
              owner.prepare_powered_calibration_session() &&
              setup.initialize_afe() && owner.prepare_preliminary(0, 512),
              "Calibration precondition failed");
        fake.refuse_feedback = mode == 0;
        fake.corrupt_feedback_controls = mode == 1;
        if (mode == 2) fake.missing_status = true;
        check(!owner.finish_preliminary(0, std::vector<std::uint8_t>(3072)) &&
              !owner.prepare_preliminary(1, 512) &&
              owner.phase() == ScanOwnerPhase::FAILED &&
              fake.feedback_calls == (mode == 2 ? 0u : 1u) &&
              fake.controls_calls == 1,
              "AFE feedback failure must latch without retry");
    }
    {
        FakeSession fake;
        ScanSetup setup(fake, fake);
        ScanOwner owner(fake, setup, fake, captured_rgb_plan());
        prepare_timing(setup, owner);
        check(owner.configure_sensor_afe_buffers() &&
              owner.prepare_powered_calibration_session() &&
              setup.initialize_afe() && owner.prepare_preliminary(0, 512),
              "Calibration precondition failed");
        check(!owner.finish_preliminary(0, std::vector<std::uint8_t>(3071)) &&
              fake.feedback_calls == 0 &&
              owner.phase() == ScanOwnerPhase::FAILED,
              "Truncated AFE line must latch before feedback");
    }
    {
        FakeSession fake;
        ScanSetup setup(fake, fake);
        ScanOwner owner(fake, setup, fake, captured_rgb_plan());
        prepare_timing(setup, owner);
        check(owner.configure_sensor_afe_buffers() &&
              owner.prepare_powered_calibration_session() &&
              setup.initialize_afe(), "Calibration precondition failed");
        check(!owner.prepare_dark(1342) && fake.controls_calls == 0,
              "Cannot skip preliminary stages");
    }
    // A pre-checked dark/bright transition must fail permanently if the
    // port refuses or reports an unexpected resulting ASIC state.
    for (int mode = 0; mode < 2; ++mode) {
        FakeSession fake;
        ScanSetup setup(fake, fake);
        ScanOwner owner(fake, setup, fake, captured_rgb_plan());
        prepare_timing(setup, owner);
        check(owner.configure_sensor_afe_buffers() &&
              owner.prepare_powered_calibration_session() &&
              setup.initialize_afe(), "Calibration precondition failed");
        for (unsigned step = 0; step < 5; ++step) {
            const auto width = preliminary_width(ScanProfile::CAPTURED_CROP, step);
            check(owner.prepare_preliminary(step, width) &&
                  owner.finish_preliminary(step,
                    std::vector<std::uint8_t>(width * 6)),
                  "Calibration precondition failed");
        }
        if (mode == 0) {
            fake.refuse_controls = true;
            check(!owner.prepare_dark(1342) &&
                  owner.phase() == ScanOwnerPhase::FAILED &&
                  fake.controls_calls == 2,
                  "Refused dark must latch");
        } else {
            check(owner.prepare_dark(1342), "Dark precondition failed");
            fake.ignored_controls = true;
            check(!owner.prepare_bright(1342) &&
                  owner.phase() == ScanOwnerPhase::FAILED &&
                  fake.controls_calls == 3,
                  "Unapplied bright/DVDSET must latch");
        }
    }
    // A rejected decision cannot emit any feedback AFE write, even if the
    // invalid word is late in the returned list. The initial eight writes
    // are performed by ScanSetup before these checks.
    for (int mode = 0; mode < 6; ++mode) {
        FakeSession fake;
        ScanSetup setup(fake, fake);
        ScanOwner owner(fake, setup, fake, captured_rgb_plan());
        prepare_timing(setup, owner);
        check(owner.configure_sensor_afe_buffers() &&
              owner.prepare_powered_calibration_session() &&
              setup.initialize_afe() && owner.prepare_preliminary(0, 512),
              "AFE selection precondition failed");
        fake.invalid_feedback_address = mode == 0;
        fake.invalid_feedback_value = mode == 1;
        fake.excessive_feedback_words = mode == 2;
        fake.short_feedback_write = mode == 3;
        fake.corrupt_after_feedback_write = mode == 4;
        if (mode == 4) fake.feedback_batch_sizes[0] = 3;
        fake.refuse_feedback = mode == 5;
        check(!owner.finish_preliminary(0, std::vector<std::uint8_t>(3072)) &&
              !owner.finish_preliminary(0, std::vector<std::uint8_t>(3072)) &&
              owner.phase() == ScanOwnerPhase::FAILED &&
              fake.feedback_calls == 1 &&
              fake.afe_calls == (mode == 3 ? 9u : mode == 4 ? 11u : 8u) &&
              owner.feedback_writes() == (mode == 4 ? 3u : 0u),
              "Unjustified or uncertain AFE feedback must latch without retry");
    }
    {
        FakeSession fake;
        ScanSetup setup(fake, fake);
        ScanOwner owner(fake, setup, fake, captured_rgb_plan());
        prepare_timing(setup, owner);
        check(owner.configure_sensor_afe_buffers() &&
              owner.prepare_powered_calibration_session() &&
              setup.initialize_afe(), "AFE budget precondition failed");
        fake.feedback_batch_sizes[0] = 32;
        fake.feedback_batch_sizes[1] = 2;
        check(owner.prepare_preliminary(0, 512) &&
              owner.finish_preliminary(0, std::vector<std::uint8_t>(3072)) &&
              owner.feedback_writes() == 32 && fake.afe_calls == 40,
              "AFE feedback bound should allow a bounded first stage");
        check(owner.prepare_preliminary(1, 512) &&
              !owner.finish_preliminary(1, std::vector<std::uint8_t>(3072)) &&
              fake.afe_calls == 40 && owner.feedback_writes() == 32 &&
              owner.phase() == ScanOwnerPhase::FAILED,
              "Cumulative AFE feedback cap must reject before partial writes");
    }
    // The whole main-image handoff is order-sensitive and single-use.
    // No main/power command may occur before the bright boundary.
    {
        FakeSession fake;
        ScanSetup setup(fake, fake);
        ScanOwner owner(fake, setup, fake, captured_rgb_plan());
        check(!owner.prepare_main_image() && !owner.start_main_image() &&
              !owner.finish_main_image() && !owner.confirm_home_idle_and_rest() &&
              fake.position_calls == 0 && fake.main_prep_calls == 0 &&
              fake.main_start_calls == 0 && fake.home_calls == 0,
              "Main stage must not be entered out of order");
    }
    // Reuse the same calibration preparation for each terminal failure mode.
    for (unsigned mode = 0; mode < 12; ++mode) {
        FakeSession fake;
        ScanSetup setup(fake, fake);
        ScanOwner owner(fake, setup, fake, captured_rgb_plan());
        prepare_timing(setup, owner);
        check(owner.configure_sensor_afe_buffers() &&
              owner.prepare_powered_calibration_session() &&
              setup.initialize_afe(), "Main negative precondition failed");
        for (unsigned step = 0; step < 5; ++step) {
            const auto width = preliminary_width(ScanProfile::CAPTURED_CROP, step);
            check(owner.prepare_preliminary(step, width) &&
                  owner.finish_preliminary(step, std::vector<std::uint8_t>(width * 6)),
                  "Main negative preliminary failed");
        }
        check(owner.prepare_dark(1342) && owner.prepare_bright(1342),
              "Main negative shading prep failed");
        fake.refuse_position = mode == 0;
        fake.wrong_position_state = mode == 1;
        fake.wrong_position_motor = mode == 9;
        if (mode <= 1 || mode == 9) {
            check(!owner.position_after_calibration() &&
                  !owner.prepare_main_image() && fake.position_calls == 1 &&
                  fake.main_prep_calls == 0 &&
                  owner.phase() == ScanOwnerPhase::FAILED,
                  "Positioning failure must block main preparation");
            continue;
        }
        check(owner.position_after_calibration(), "Main negative position failed");
        fake.refuse_main_prep = mode == 2;
        fake.corrupt_main_prep = mode == 3;
        fake.corrupt_main_prep_motor = mode == 10;
        fake.shift_main_prep_gpio_pins = mode == 11;
        if (mode <= 3 || mode == 10 || mode == 11) {
            check(!owner.prepare_main_image() && !owner.start_main_image() &&
                  fake.main_prep_calls == 1 && fake.main_start_calls == 0 &&
                  owner.phase() == ScanOwnerPhase::FAILED,
                  "Uncertain main preparation must block trigger");
            continue;
        }
        check(owner.prepare_main_image(), "Main negative prep failed");
        fake.refuse_main_start = mode == 4;
        fake.corrupt_main_start = mode == 5;
        if (mode == 4) {
            check(!owner.start_main_image() &&
                  !owner.finish_main_image() &&
                  fake.main_start_calls == 1 && fake.home_calls == 0 &&
                  owner.phase() == ScanOwnerPhase::FAILED,
                  "Refused main trigger must block image lifecycle");
            continue;
        }
        if (mode == 5) {
            // A changed REG01 readback after REG0F is nonfatal; the main
            // candidate still verifies USB reads and pre-start geometry.
            check(owner.start_main_image() && fake.main_start_calls == 1 &&
                  owner.phase() == ScanOwnerPhase::MAIN_STARTED,
                  "Post-trigger value mismatch aborted a moving scan");
            continue;
        }
        check(owner.start_main_image(), "Main negative trigger failed");
        fake.refuse_home = mode == 6;
        fake.corrupt_home = mode == 7;
        if (mode == 8) fake.missing_status = true;
        check(owner.finish_main_image() && !owner.confirm_home_idle_and_rest() &&
              !owner.confirm_home_idle_and_rest() && fake.home_calls == 1 &&
              owner.phase() == ScanOwnerPhase::FAILED,
              "Missing/contradictory HOME observation must latch");
    }
    {
        FakeSession fake;
        ScanSetup setup(fake, fake);
        ScanOwner owner(fake, setup, fake, captured_rgb_plan());
        fake.fail_read_at = 3;
        check(!owner.verify_or_prepare_idle_e1() && fake.sensor_calls == 0 &&
              fake.powered_calls == 0, "Missing register response must block");
    }
}

/** Guards added with the motor-capable port operations. */
void motion_stage_guards()
{
    const auto powered = [](FakeSession&, ScanSetup& setup,
                            ScanOwner& owner) {
        prepare_timing(setup, owner);
        check(owner.configure_sensor_afe_buffers() &&
              owner.prepare_powered_calibration_session() &&
              setup.initialize_afe(), "Motion guard precondition failed");
    };
    // The first feed is requested once, only from the verified powered
    // state, and its reported result is checked before any control write.
    for (unsigned mode = 0; mode < 6; ++mode) {
        FakeSession fake;
        ScanSetup setup(fake, fake);
        ScanOwner owner(fake, setup, fake, captured_rgb_plan());
        powered(fake, setup, owner);
        fake.refuse_feed = mode == 0;
        fake.feed_still_home = mode == 1;
        fake.feed_still_moving = mode == 2;
        if (mode == 3) fake.registers[0x22] = 0x01;      // Not the powered state.
        fake.refuse_initial_words = mode == 4;
        fake.refuse_line = mode == 5;
        check(!owner.prepare_preliminary(0, 512) &&
              owner.phase() == ScanOwnerPhase::FAILED &&
              !owner.prepare_preliminary(0, 512),
              "Faulty calibration feed or line staging accepted");
        check(fake.feed_calls == (mode == 3 ? 0u : 1u), "Feed requested twice or unguarded");
        check(fake.controls_calls == (mode >= 4 ? 1u : 0u),
              "Calibration controls entered after a faulty feed");
        check(fake.afe_calls == 8, "AFE written after a faulty stage");
        check(fake.line_calls == (mode == 5 ? 1u : 0u), "Line staged after a fault");
    }
    {
        // A line preparation that changes the control state is rejected.
        FakeSession fake;
        ScanSetup setup(fake, fake);
        ScanOwner owner(fake, setup, fake, captured_rgb_plan());
        powered(fake, setup, owner);
        fake.line_corrupts_controls = true;
        check(!owner.prepare_preliminary(0, 512) &&
              owner.phase() == ScanOwnerPhase::FAILED,
              "Control change during line staging accepted");
    }
    // A refused dark/bright AFE selection stops before the next stage; in
    // particular the motor-active bright controls are never requested.
    for (unsigned mode = 0; mode < 2; ++mode) {
        FakeSession fake;
        ScanSetup setup(fake, fake);
        ScanOwner owner(fake, setup, fake, captured_rgb_plan());
        powered(fake, setup, owner);
        for (unsigned step = 0; step < 5; ++step) {
            const auto width = preliminary_width(ScanProfile::CAPTURED_CROP, step);
            check(owner.prepare_preliminary(step, width) &&
                  owner.finish_preliminary(step, std::vector<std::uint8_t>(width * 6)),
                  "Stage selection precondition failed");
        }
        check(fake.feed_calls == 1 && fake.line_calls == 5 && fake.initial_calls == 1,
              "Feed, line or initial-word count differs");
        if (mode == 0) {
            fake.refuse_stage_words = true;
            check(!owner.prepare_dark(1342) && !owner.prepare_bright(1342) &&
                  fake.controls_calls == 2, "Refused dark words did not stop");
        } else {
            check(owner.prepare_dark(1342), "Dark preparation failed");
            fake.refuse_stage_words = true;
            check(!owner.prepare_bright(1342) && fake.controls_calls == 2 &&
                  fake.registers[0x02] == 0x00,
                  "Bright motor power requested without its AFE words");
        }
    }
    // End of scan: the scan-enable clear precedes the passive HOME wait,
    // and phase power is removed only after HOME/idle was confirmed.
    for (unsigned mode = 0; mode < 5; ++mode) {
        FakeSession fake;
        ScanSetup setup(fake, fake);
        ScanOwner owner(fake, setup, fake, captured_rgb_plan());
        powered(fake, setup, owner);
        for (unsigned step = 0; step < 5; ++step) {
            const auto width = preliminary_width(ScanProfile::CAPTURED_CROP, step);
            check(owner.prepare_preliminary(step, width) &&
                  owner.finish_preliminary(step, std::vector<std::uint8_t>(width * 6)),
                  "End-of-scan precondition failed");
        }
        check(owner.prepare_dark(1342) && owner.prepare_bright(1342) &&
              owner.position_after_calibration() && owner.prepare_main_image() &&
              owner.start_main_image(), "End-of-scan staging failed");
        fake.refuse_clear = mode == 0;
        fake.corrupt_home = mode == 1;
        fake.refuse_rest = mode == 2;
        fake.ignored_rest = mode == 3;
        const bool ok = owner.finish_main_image() && owner.confirm_home_idle_and_rest();
        check(ok == (mode == 4), "Wrong end-of-scan verdict");
        check(fake.clear_calls == 1 && fake.home_calls == (mode == 0 ? 0u : 1u),
              "HOME wait without the scan-enable clear");
        check(fake.rest_calls == (mode >= 2 ? 1u : 0u),
              "Phase power changed without confirmed HOME");
        if (mode == 4)
            check(fake.registers[0x02] == 0x48 &&
                  owner.phase() == ScanOwnerPhase::HOME_CONFIRMED,
                  "Completed scan did not rest at HOME");
        else
            check(owner.phase() == ScanOwnerPhase::FAILED,
                  "Faulty end of scan not latched");
    }
}

void motor_step_boundary_tests()
{
    // Synthetic fault before the motion boundary: no timing or sensor write.
    {
        FakeSession fake;
        fake.registers[0x22] = 0x80;
        ScanSetup setup(fake, fake);
        ScanOwner owner(fake, setup, fake, captured_rgb_plan());
        check(!owner.verify_or_prepare_idle_e1() && fake.sensor_calls == 0 &&
              fake.powered_calls == 0, "Motor FWDSTEP mismatch accepted at E1");
    }
    {
        FakeSession fake;
        ScanSetup setup(fake, fake);
        ScanOwner owner(fake, setup, fake, captured_rgb_plan());
        prepare_timing(setup, owner);
        check(owner.configure_sensor_afe_buffers(), "Sensor stage failed");
        fake.registers[0x23] = 0x80;
        check(!owner.prepare_powered_calibration_session() &&
              fake.powered_calls == 0,
              "Motor BWDSTEP mismatch accepted before powered transition");
    }
    {
        FakeSession fake;
        fake.wrong_powered_motor_steps = true;
        ScanSetup setup(fake, fake);
        ScanOwner owner(fake, setup, fake, captured_rgb_plan());
        prepare_timing(setup, owner);
        check(owner.configure_sensor_afe_buffers(), "Sensor stage failed");
        check(!owner.prepare_powered_calibration_session() &&
              owner.phase() == ScanOwnerPhase::FAILED &&
              fake.powered_calls == 1,
              "Motor step registers not checked after powered transition");
    }
}

int main()
{
    motor_step_boundary_tests();
    try {
        happy_path();
        negative_cases();
        motion_stage_guards();
        std::puts("OPTICBOOK4800_SCAN_OWNER_OK");
    } catch (const std::exception& e) {
        std::fprintf(stderr, "SCAN300 OWNER ERROR: %s\n", e.what());
        return 1;
    }
    return 0;
}
