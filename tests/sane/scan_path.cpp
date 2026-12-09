// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief End-to-end RGB 300-dpi path over a synthetic GL845 transport.
 *
 * Runs the real candidate, stages, owner, calibration workflow, AFE
 * feedback and bounded port together. This checks order, budgets and
 * fail-closed behaviour of the host code only. No scanner, libusb or
 * private trace is used, and nothing here validates the hardware.
 */
#include "gl845_scan_sim.h"
#include "scan_plan_fixture.h"

#include "../../sane/backend/opticbook4800/opticbook4800_afe_feedback.h"
#include "../../sane/backend/opticbook4800/opticbook4800_calibration.h"
#include "../../sane/backend/opticbook4800/opticbook4800_motor_tables.h"
#include "../../sane/backend/opticbook4800/opticbook4800_scan_owner.h"

#include <cstdio>
#include <cstring>

using namespace gl845sim;

namespace {

struct Collect final : RawImageOutput {
    std::vector<std::uint8_t> bytes;
    bool write(const std::uint8_t* data, std::size_t size) override
    {
        bytes.insert(bytes.end(), data, data + size);
        return true;
    }
};

struct Run {
    Gl845Sim sim;
    MemoryJournal journal;
    Collect output;
    ScanResult result{};
    bool port_failed = false;
    unsigned port_moves = 0;
    bool clamped = false;

    void go()
    {
        BoundedScanUsbPort port(sim, journal, captured_rgb_plan());
        ScanSetup setup(port, port);
        RgbAfeFeedback feedback;
        ScanOwner owner(port, setup, feedback, captured_rgb_plan());

        ScanPipeline candidate(owner, port, output, captured_rgb_plan());
        result = candidate.run(MainStartMode::RGB);
        port_failed = port.failed();
        port_moves = port.move_commands();
        clamped = feedback.clamped();
    }
};

std::size_t find(const std::vector<std::string>& log, const std::string& text,
                 std::size_t from = 0)
{
    for (std::size_t i = from; i < log.size(); ++i)
        if (log[i] == text) return i;
    return log.size();
}

unsigned count(const std::vector<std::string>& log, const std::string& prefix)
{
    unsigned n = 0;
    for (const auto& line : log)
        if (line.compare(0, prefix.size(), prefix) == 0) ++n;
    return n;
}

void test_complete_scan()
{
    Run run;
    run.go();
    const auto& sim = run.sim;
    const auto& log = sim.log;
    if (run.result.disposition != ScanDisposition::COMPLETE) {
        std::fprintf(stderr, "last phase %d\n", static_cast<int>(run.result.last_phase));
        for (std::size_t i = log.size() > 12 ? log.size() - 12 : 0; i < log.size(); ++i)
            std::fprintf(stderr, "  %s\n", log[i].c_str());
    }
    check(run.result.disposition == ScanDisposition::COMPLETE, "Scan did not complete");
    check(!run.port_failed && sim.hazards.empty(), "Port failed or model hazard");
    check(!run.clamped, "Synthetic AFE feedback unexpectedly clamped");
    check(sim.scan_finish_delay_ms == 40 &&
          find(sim.log, "W 03=00", find(sim.log, "START moving scan")) < sim.log.size(),
          "Scan completion did not reach the lamp-off stage");

    // Image bytes cross the whole stack unchanged.
    check(run.output.bytes.size() == 8341872u, "Wrong image size");
    for (std::uint32_t i = 0; i < run.output.bytes.size(); i += 4099)
        check(run.output.bytes[i] == Gl845Sim::image_byte(i), "Image byte altered");

    // Ten actions: two feeds, seven calibration starts, one main start.
    check(sim.moves == 10 && run.port_moves == 10, "Wrong REG0F count");
    check(count(log, "START feed") == 2 && count(log, "START stationary scan") == 6 &&
          count(log, "START moving scan") == 2 && count(log, "AUTO return") == 1,
          "Wrong action mix");
    check(count(log, "W 0e=") == 0, "SCANRESET written");

    // Final state: HOME, phases unpowered, lamp off.
    check(sim.position == 0 && sim.regs[0x02] == 0x48 && sim.regs[0x03] == 0x00 &&
          (sim.regs[0x01] & 1) == 0, "Wrong final state");

    // Every motor-capable command has its journal record, in order.
    const char* const expected[] = {
        "SESSION_POWERED", "CAL_FEED_SENT", "CAL_LINE_1_SENT", "CAL_LINE_2_SENT",
        "CAL_LINE_3_SENT", "CAL_LINE_4_SENT", "CAL_LINE_5_SENT", "CAL_DARK_SENT",
        "CAL_BRIGHT_SENT", "POSITION_FEED_SENT", "MAIN_SCAN_SENT", "IMAGE_COMPLETE",
        "HOME_IDLE_OBSERVED", "SCAN_RESTED"
    };
    check(run.journal.events.size() == sizeof expected / sizeof *expected,
          "Unexpected journal length");
    for (std::size_t i = 0; i < run.journal.events.size(); ++i)
        check(run.journal.events[i] == expected[i], "Journal order differs");

    // Order of the motor-relevant writes.
    const auto power = find(log, "W 02=78");
    const auto feed1 = find(log, "START feed");
    const auto unpower = find(log, "W 02=00", feed1);
    const auto bright_power = find(log, "W 02=10", unpower);
    const auto position = find(log, "W 02=18", bright_power);
    const auto feed2 = find(log, "START feed", position);
    const auto agohome = find(log, "W 02=30", feed2);
    const auto main_start = find(log, "START moving scan", agohome);
    const auto rest = find(log, "W 02=48", main_start);
    check(power < feed1 && feed1 < unpower && unpower < bright_power &&
          bright_power < position && position < feed2 && feed2 < agohome &&
          agohome < main_start && main_start < rest && rest < log.size(),
          "Motor state order differs");
    // No motor-active write precedes the powered boundary, and REG02=0x30
    // is written exactly once, after the positioning feed.
    for (std::size_t i = 0; i < power; ++i)
        check(log[i].compare(0, 5, "W 02=") != 0 && log[i].compare(0, 5, "W 0f=") != 0 &&
              log[i].compare(0, 5, "W 22=") != 0 && log[i].compare(0, 5, "W 23=") != 0 &&
              log[i].compare(0, 5, "W 6c=") != 0 && log[i].compare(0, 3, "UP ") != 0,
              "Motor-related write before the powered boundary");
    check(count(log, "W 02=30") == 1, "REG02=0x30 written more than once");
    // The six stationary acquisitions happen with the phases unpowered.
    for (std::size_t i = unpower; i < bright_power; ++i)
        check(log[i] != "START moving scan" && log[i] != "START feed",
              "Motion inside the stationary calibration stages");

    // Motor tables: exact generator output in the observed slots.
    const auto slow437 = motor_curve(MotorCurveKind::SLOW, 437);
    const auto slow1750 = motor_curve(MotorCurveKind::SLOW, 1750);
    const auto fast = motor_curve_bytes(motor_curve(MotorCurveKind::RETURN), 1024);
    check(sim.uploads.size() == 21, "Wrong number of AHB uploads");
    const auto is = [&sim](std::size_t i, std::uint32_t address, std::uint32_t logical,
                           const std::vector<std::uint8_t>& bytes) {
        return sim.uploads[i].address == address &&
               sim.uploads[i].logical_bytes == logical && sim.uploads[i].bytes == bytes;
    };
    std::vector<std::uint8_t> still(512, 0);
    still[0] = still[2] = 0xac; still[1] = still[3] = 0x0d;
    std::vector<std::uint8_t> gamma(512);
    for (unsigned i = 0; i < 256; ++i) {
        const unsigned v = std::min(65535u, (i + 1) * 256u);
        gamma[2 * i] = static_cast<std::uint8_t>(v);
        gamma[2 * i + 1] = static_cast<std::uint8_t>(v >> 8);
    }
    check(is(0, 0x10000000, 2048, motor_curve_bytes(slow437, 1024)) &&
          is(1, 0x10004000, 2048, motor_curve_bytes(slow437, 1024)) &&
          is(2, 0x10008000, 512, motor_curve_bytes(slow437, 256)) &&
          is(3, 0x1000c000, 2048, fast) && is(4, 0x10010000, 2048, fast),
          "Tables before the first feed differ");
    check(is(5, 0x10000000, 4, still) && is(6, 0x10004000, 4, still) &&
          is(7, 0x10008000, 4, still), "Stationary tables differ");
    check(sim.uploads[8].address == 0x10014000 && sim.uploads[8].logical_bytes == 16352,
          "Dark shading upload missing");
    check(is(9, 0x10000000, 2048, motor_curve_bytes(slow1750, 1024)) &&
          is(10, 0x10004000, 2048, motor_curve_bytes(slow1750, 1024)) &&
          is(11, 0x10008000, 512, motor_curve_bytes(slow1750, 256)),
          "Bright-stage tables differ");
    check(sim.uploads[12].address == 0x10014000, "Bright shading upload missing");
    check(is(13, 0x1000c000, 2048, fast) && is(14, 0x10010000, 2048, fast) &&
          is(15, 0x10000000, 2048, motor_curve_bytes(slow437, 1024)) &&
          is(16, 0x10004000, 2048, motor_curve_bytes(slow437, 1024)) &&
          is(17, 0x10008000, 512, motor_curve_bytes(slow437, 256)),
          "Positioning or main-scan tables differ");
    check(is(18, 0x01000000, 512, gamma) && is(19, 0x01000200, 512, gamma) &&
          is(20, 0x01000400, 512, gamma), "Gamma tables differ");

    // AFE: eight initial words plus the 33 selected by the feedback rule.
    check(count(log, "AFE ") == 41, "Wrong AFE word count");
    // The model's black response gives the same first offsets as the
    // fitted rule predicts: ceil(-base/slope) = 1, 10, 14.
    const auto first_offsets = find(log, "AFE 5=001");
    check(first_offsets < log.size() && log[first_offsets + 1] == "AFE 6=00a" &&
          log[first_offsets + 2] == "AFE 7=00e", "First solved offsets differ");

    // The six one-line and dark/bright reads, in the captured sizes.
    const char* const reads[] = {"READ 3072", "READ 3072", "READ 15582", "READ 3072",
                                 "READ 3072", "READ 257664", "READ 386496",
                                 "READ 8341872"};
    std::size_t cursor = 0;
    for (const auto* read : reads) {
        cursor = find(log, read, cursor);
        check(cursor < log.size(), "Expected read missing or out of order");
        ++cursor;
    }
}

/** A fault must end the run without any later command or model hazard. */
void expect_stopped(Run& run, const char* what, unsigned max_moves)
{
    run.go();
    if (run.result.disposition == ScanDisposition::COMPLETE ||
        !run.sim.hazards.empty() || run.sim.moves > max_moves)
        std::fprintf(stderr, "variant: %s (moves %u)\n", what, run.sim.moves);
    check(run.result.disposition != ScanDisposition::COMPLETE, "Faulty run completed");
    check(run.port_failed, "Port not poisoned after a fault");
    check(run.sim.hazards.empty(), "Model hazard after a fault");
    check(run.sim.moves <= max_moves, "REG0F sent after a fault");
    check(count(run.sim.log, "W 0e=") == 0, "SCANRESET attempted");
    // No improvised return: REG02.MTRREV is never set by this path.
    for (const auto& line : run.sim.log)
        if (line.compare(0, 5, "W 02=") == 0)
            check((std::stoul(line.substr(5), nullptr, 16) & 0x04) == 0,
                  "Reverse motor direction written");
}

void test_motion_faults()
{
    {
        Run run; run.sim.motor_never_starts = true;
        expect_stopped(run, "motor never starts", 1);
        check(run.sim.position == 0, "Carriage moved in the model");
    }
    {
        Run run; run.sim.feed_never_ends = true;
        expect_stopped(run, "feed never ends", 1);
        // The expired wait is followed by no write at all.
        check(run.sim.log.back() == "START feed", "Write after an expired feed wait");
        check(run.result.disposition == ScanDisposition::RECOVERY_REQUIRED,
              "Expired wait not reported as needing recovery");
    }
    {
        Run run; run.sim.data_never_ready = true;
        expect_stopped(run, "data never ready", 2);
        check(run.sim.log.back() == "START stationary scan",
              "Write after an expired data wait");
    }
    {
        // The final byte of an image is not SCANFSH. A delayed status
        // must be polled before any end-of-scan register write.
        Run run; run.sim.scan_finish_delay_ms = 500;
        run.go();
        check(run.result.disposition == ScanDisposition::COMPLETE &&
              run.sim.hazards.empty() && run.journal.has("IMAGE_COMPLETE"),
              "Delayed SCANFSH was not respected");
    }
    {
        Run run; run.sim.scan_finish_stuck_low = true;
        expect_stopped(run, "scan finish never reported", 10);
        const auto bright_start = find(run.sim.log, "START moving scan");
        const auto main_start = find(run.sim.log, "START moving scan", bright_start + 1);
        check(main_start < run.sim.log.size() &&
              !run.journal.has("IMAGE_COMPLETE") &&
              find(run.sim.log, "W 03=00", main_start) == run.sim.log.size() &&
              find(run.sim.log, "W 01=22", main_start) == run.sim.log.size() &&
              run.sim.regs[0x01] == 0x23,
              "End-of-scan writes issued without SCANFSH");
    }
    for (unsigned fault = 0; fault < 2; ++fault) {
        Run run;
        run.sim.finish_status_bad_marker = fault == 0;
        run.sim.finish_powerbit_missing = fault == 1;
        expect_stopped(run, "invalid scan-finish status", 10);
        const auto bright_start = find(run.sim.log, "START moving scan");
        const auto main_start = find(run.sim.log, "START moving scan", bright_start + 1);
        check(main_start < run.sim.log.size() &&
              !run.journal.has("IMAGE_COMPLETE") &&
              find(run.sim.log, "W 01=22", main_start) == run.sim.log.size() &&
              find(run.sim.log, "W 03=00", main_start) == run.sim.log.size(),
              "Unverified scan-finish status permitted an end-of-scan write");
    }
    {
        Run run; run.sim.bad_main_readback = true;
        run.go();
        check(run.result.disposition == ScanDisposition::COMPLETE &&
              !run.port_failed && run.sim.hazards.empty() &&
              run.output.bytes.size() == 8341872,
              "Noncritical main-start readback aborted active acquisition");
    }
    {
        Run run; run.sim.no_return_home = true;
        expect_stopped(run, "no return to HOME", 10);
        // Lamp off and scan-enable clear are the observed end of the scan;
        // nothing follows them, in particular no REG02 write.
        check(run.sim.log.back() == "W 01=22" && run.sim.regs[0x02] == 0x30,
              "Write after an expired HOME wait");
        check(!run.journal.has("HOME_IDLE_OBSERVED") && !run.journal.has("SCAN_RESTED"),
              "HOME falsely journaled");
    }
    {
        // A missing FEEDFSH flag is noted but does not strand the carriage.
        Run run; run.sim.feed_flag_stuck_low = true;
        run.go();
        check(run.result.disposition == ScanDisposition::COMPLETE &&
              run.journal.has("NOTE_FEEDFSH_NOT_SEEN") && run.sim.position == 0,
              "Missing FEEDFSH was treated as fatal");
    }
}

void test_journal_blocks_commands()
{
    struct Case { const char* event; unsigned max_moves; bool powered; };
    const Case cases[] = {
        {"SESSION_POWERED", 0, false}, {"CAL_FEED_SENT", 0, true},
        {"CAL_LINE_1_SENT", 1, true}, {"CAL_DARK_SENT", 6, true},
        {"CAL_BRIGHT_SENT", 7, true}, {"POSITION_FEED_SENT", 8, true},
        {"MAIN_SCAN_SENT", 9, true}
    };
    for (const auto& item : cases) {
        Run run;
        run.journal.refuse = item.event;
        expect_stopped(run, item.event, item.max_moves);
        check(run.sim.moves == item.max_moves, "Command sent without its journal record");
        check((run.sim.powered_writes != 0) == item.powered,
              "Motor power differs from the journaled state");
    }
}

void test_completion_journal_faults()
{
    {
        Run run;
        run.journal.refuse = "HOME_IDLE_OBSERVED";
        expect_stopped(run, "HOME observation journal failure", 10);
        check(run.result.disposition == ScanDisposition::RECOVERY_REQUIRED &&
              !run.journal.has("HOME_IDLE_OBSERVED") &&
              !run.journal.has("SCAN_RESTED") &&
              run.sim.position == 0 && run.sim.regs[0x02] == 0x30 &&
              find(run.sim.log, "W 02=48") == run.sim.log.size(),
              "Unjournaled HOME observation permitted a phase-power write");
    }
    {
        Run run;
        run.journal.refuse = "SCAN_RESTED";
        expect_stopped(run, "completion journal failure", 10);
        check(run.result.disposition == ScanDisposition::RECOVERY_REQUIRED &&
              run.journal.has("HOME_IDLE_OBSERVED") &&
              !run.journal.has("SCAN_RESTED") &&
              run.sim.position == 0 && run.sim.regs[0x02] == 0x48 &&
              find(run.sim.log, "W 02=48") < run.sim.log.size(),
              "Failed final journal record incorrectly reported scan success");
    }
}

void test_transport_faults()
{
    // Reference run to learn how many acknowledgements a full scan uses.
    unsigned acks = 0;
    {
        Run run; run.go();
        for (const auto& line : run.sim.log)
            if (line.compare(0, 2, "W ") == 0 || line.compare(0, 4, "AFE ") == 0) ++acks;
    }
    check(acks > 100, "Unexpectedly few register writes");
    // A lost acknowledgement at ANY register transfer stops the session:
    // no later control-OUT, bulk transfer or REG0F is issued.
    unsigned tested = 0;
    for (int k = 0; k < 260; k += 1) {
        Run run;
        run.sim.fail_ack_after = k;
        run.go();
        if (run.sim.fail_ack_after < 0) {
            ++tested;
            check(run.result.disposition != ScanDisposition::COMPLETE &&
                  run.port_failed && run.sim.hazards.empty(),
                  "Lost acknowledgement not fatal");
        } else {
            check(run.result.disposition == ScanDisposition::COMPLETE,
                  "Run failed without an injected fault");
            break;
        }
    }
    check(tested > 100, "Acknowledgement sweep too short");

    for (int k = 0; k < 21; ++k) {
        Run run; run.sim.fail_upload_after = k;
        expect_stopped(run, "upload failure", 10);
        check(run.sim.uploads.size() == static_cast<std::size_t>(k),
              "Upload repeated or continued after a failure");
    }
    for (int k = 0; k < 12; ++k) {
        Run run; run.sim.short_bulk_in_after = k;
        expect_stopped(run, "bulk IN failure", 10);
    }
    {
        Run run; run.sim.bad_marker = true;
        expect_stopped(run, "bad read marker", 0);
        check(run.sim.control_outs == 0 &&
              run.result.disposition == ScanDisposition::BLOCKED_BEFORE_MOTION,
              "Bad marker allowed a write");
    }
    {
        Run run; run.sim.upload_busy_reads = 5;
        expect_stopped(run, "upload never completes", 0);
        check(run.sim.uploads.size() == 1, "Table resent after a busy status");
    }
}

// Only the two actions of the reviewed Windows calibration prefix may run
// in this proposed (not hardware-authorized) mode. The synthetic scanner
// cannot establish a safe HOME recovery; the real tool journals UNCERTAIN.
void test_preconditions()
{
    // Not at HOME, lamp already on, counters dirty: refused before power.
    for (unsigned variant = 0; variant < 4; ++variant) {
        Run run;
        if (variant == 0) run.sim.position = 300;
        if (variant == 1) run.sim.regs[0x02] = 0x58;
        if (variant == 2) run.sim.regs[0x22] = 0x80;
        if (variant == 3) run.sim.regs[0x52] ^= 0x01;
        run.go();
        check(run.result.disposition == ScanDisposition::BLOCKED_BEFORE_MOTION &&
              run.sim.moves == 0 && run.sim.powered_writes == 0 &&
              run.journal.events.empty(), "Bad precondition reached the motor boundary");
    }
}

} // namespace

int main()
{
    try {
        test_complete_scan();
        test_motion_faults();
        test_journal_blocks_commands();
        test_completion_journal_faults();
        test_transport_faults();
        test_preconditions();
    } catch (const std::exception& error) {
        std::fprintf(stderr, "FAILED: %s\n", error.what());
        return 1;
    }
    std::puts("OPTICBOOK4800_SCAN_PATH_OK");
    return 0;
}
