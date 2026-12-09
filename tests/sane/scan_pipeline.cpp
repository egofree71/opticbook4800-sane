// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief USB-free integration checks for the 300-dpi audit candidate.
 *
 * Fake hardware stages deliberately perform no USB or motor operation.
 */
#include "opticbook4800_scan_pipeline.h"
#include "scan_plan_fixture.h"
#include "opticbook4800_scan_observer.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using namespace opticbook4800;

void check(bool good, const char* reason)
{
    if (!good) throw std::runtime_error(reason);
}

// A fake read-only register bank exercises the same collector that a future
// exclusive USB owner will use. Only state-changing stages remain stubs.
struct FakeRegisterReader : ScanRegisterReader {
    std::array<std::uint8_t, 256> registers{};
    int failed_address = -1;
    bool read_register(std::uint8_t address, std::uint8_t& value) override {
        if (address == failed_address) return false;
        value = registers[address];
        return true;
    }
};

struct FakeStages : ScanHardwareStages {
    int fail_step = -1;
    int calls = 0;
    bool wrong_snapshot = false;
    bool fail_main_snapshot_read = false;
    bool wrong_ready_snapshot = false;
    bool missing_ready_snapshot = false;
    bool scan_already_enabled = false;
    int unsafe_status_step = -1;
    bool fail_status_read = false;
    std::vector<std::string> events;
    FakeRegisterReader registers;
    ScanRegisterObserver observer{registers};

    bool step(const char* label) {
        events.push_back(label);
        return calls++ != fail_step;
    }
    bool verify_or_prepare_idle_e1() override { return step("e1"); }
    bool configure_sensor_afe_buffers(MainStartMode requested) override {
        mode = requested;
        return step("sensor");
    }
    bool read_motor_audit_status(MotorAuditStatus& status) override {
        const bool before_motion = calls == 2;
        const bool passed = step(before_motion ? "pre_motion" : "pre_main");
        if (!passed) return false;
        registers.registers.fill(0);
        registers.failed_address = fail_status_read ? 0x41 : -1;
        registers.registers[0x01] = 0x22;
        registers.registers[0x02] = before_motion ? 0x48 : 0x30;
        registers.registers[0x40] = 0xf0;
        registers.registers[0x41] = before_motion ? 0xd8 : 0xd0;
        registers.registers[0x48] = before_motion ? 0 : 12;
        if (unsafe_status_step == (before_motion ? 0 : 1))
            registers.registers[0x41] |= 0x01;
        return observer.read_motor_audit_status(status);
    }
    bool calibrate_and_position(MainStartMode) override { return step("calibration"); }
    bool prepare_main_image(MainStartMode) override { return step("prepare_main"); }
    void setup_snapshot(bool ready) {
        registers.failed_address = missing_ready_snapshot && ready ? 0x39 : -1;
        registers.registers.fill(0);
        for (const auto& r : kMainStart300Common)
            registers.registers[r.address] =
                r.address == 0x01 && ready && !scan_already_enabled ? 0x22 : r.value;
        for (const auto& r : main_start_mode_bytes(mode))
            registers.registers[r.address] = r.value;
        if (ready && wrong_ready_snapshot) registers.registers[0x39] = 0x00;
        if (!ready && wrong_snapshot) registers.registers[0x02] = 0x00;
    }
    bool read_main_ready_snapshot(MainStartSnapshot& out) override {
        if (!step("ready")) return false;
        setup_snapshot(true);
        return observer.read_main_ready_snapshot(fixture_scan_plan(ScanProfile::CAPTURED_CROP, mode), out);
    }
    bool start_main_image(MainStartMode) override { return step("start"); }
    bool read_main_start_snapshot(MainStartSnapshot& out) override {
        if (!step("snapshot")) return false;
        setup_snapshot(false);
        if (fail_main_snapshot_read) registers.failed_address = 0x39;
        return observer.read_main_start_snapshot(fixture_scan_plan(ScanProfile::CAPTURED_CROP, mode), out);
    }
    bool finish_main_image() override { return step("image_complete"); }
    bool confirm_home_idle_and_rest() override { return step("home"); }
    MainStartMode mode = MainStartMode::RGB;
};

struct FakePort : ImageUsbPort {
    int headers = 0;
    int bulks = 0;
    int header_bytes = 8;
    bool fail_bulk = false;
    std::uint64_t cursor = 0;
    std::vector<std::string>* trace = nullptr;
    int send_image_read(const std::uint8_t* bytes, unsigned size, unsigned timeout) override {
        ++headers;
        if (trace) trace->push_back("ahb");
        check(bytes != nullptr && size == 8 && timeout == 2000, "invalid AHB call");
        check(bytes[0] == 0 && bytes[1] == 0 && bytes[2] == 0 && bytes[3] == 0x10,
              "incorrect AHB address");
        return header_bytes;
    }
    ChunkRead receive_image(std::uint8_t* data, std::size_t n, unsigned timeout) override {
        ++bulks;
        check(n <= 65536 && timeout == 2000, "unbounded bulk transfer");
        if (fail_bulk) return {ChunkStatus::FAILED, 0};
        // Intentionally fragmented USB completions across exact read blocks.
        const auto count = std::min<std::size_t>(n, 8191);
        for (std::size_t i = 0; i != count; ++i)
            data[i] = static_cast<std::uint8_t>((cursor + i) & 0xff);
        cursor += count;
        return {ChunkStatus::OK, count};
    }
};

struct FakeOutput : RawImageOutput {
    std::uint64_t count = 0;
    bool fail = false;
    bool wrong_bytes = false;
    bool write(const std::uint8_t* bytes, std::size_t size) override {
        if (fail) return false;
        for (std::size_t i = 0; i != size; ++i)
            if (bytes[i] != static_cast<std::uint8_t>((count + i) & 0xff))
                wrong_bytes = true;
        count += size;
        return !wrong_bytes;
    }
};

void full_frame(MainStartMode mode)
{
    FakeStages stages;
    stages.mode = mode;
    FakePort port;
    FakeOutput output;
    const auto plan = fixture_scan_plan(ScanProfile::CAPTURED_CROP, mode);
    ScanPipeline scan(stages, port, output, plan);
    bool published = false;
    const auto result = scan.run(mode, [&] {
        check(stages.events.back() == "image_complete" &&
              output.count == main_start_frame(mode).declared_bytes,
              "Publication before verified image completion");
        published = true;
    });
    const auto expected = main_start_frame(mode).declared_bytes;
    check(result.disposition == ScanDisposition::COMPLETE &&
          result.last_phase == ScanPhase::VERIFY_HOME_IDLE &&
          result.image_bytes == expected && output.count == expected &&
          port.cursor == expected && port.headers == 1 && port.bulks > 1 &&
          published && stages.calls == 11 && stages.events.back() == "home" &&
          stages.events[4] == "prepare_main" && stages.events[6] == "ready" &&
          stages.events[7] == "start" && stages.events[8] == "snapshot" &&
          !output.wrong_bytes, "full-frame workflow failed");
    check(scan.run(mode).disposition == ScanDisposition::BLOCKED_BEFORE_MOTION &&
          port.headers == 1 && stages.calls == 11, "second scan was executed");
}

void failures()
{
    {
        FakeStages stages;
        FakePort port;
        FakeOutput output;
        ScanPipeline scan(stages, port, output, captured_rgb_plan());
        check(scan.run(MainStartMode::GRAY).disposition == ScanDisposition::BLOCKED_BEFORE_MOTION &&
              stages.calls == 0 && port.headers == 0,
              "A mode inconsistent with the borrowed plan reached the hardware stages");
    }
    for (int fail = 0; fail != 11; ++fail) {
        FakeStages stages;
        stages.fail_step = fail;
        FakePort port;
        FakeOutput output;
        const auto plan = fixture_scan_plan(ScanProfile::CAPTURED_CROP, MainStartMode::RGB);
        ScanPipeline scan(stages, port, output, plan);
        bool published = false;
        auto result = scan.run(MainStartMode::RGB, [&] { published = true; });
        check(result.disposition == (fail < 3 ? ScanDisposition::BLOCKED_BEFORE_MOTION :
                                                ScanDisposition::RECOVERY_REQUIRED),
              "incorrect recovery classification for failed stage");
        check(port.headers == (fail >= 9 ? 1 : 0), "AHB before verified main start");
        check(published == (fail == 10), "Published on incomplete hardware image");
        check(stages.calls == fail+1, "later hardware step after failure");
    }
    {
        FakeStages stages;
        FakePort port;
        FakeOutput output;
        const auto plan = fixture_scan_plan(ScanProfile::CAPTURED_CROP, MainStartMode::RGB);
        ScanPipeline scan(stages, port, output, plan);
        const auto result = scan.run(MainStartMode::RGB, [] {
            throw std::runtime_error("host image processing");
        });
        check(result.disposition == ScanDisposition::IMAGE_CALLBACK_FAILED_RESTED &&
              stages.events.back() == "home", "Host publication failure skipped HOME");
    }
    for (int problem = 0; problem != 3; ++problem) {
        FakeStages stages;
        stages.mode = MainStartMode::GRAY;
        FakePort port;
        FakeOutput output;
        const auto plan = fixture_scan_plan(ScanProfile::CAPTURED_CROP, MainStartMode::GRAY);
        ScanPipeline scan(stages, port, output, plan);
        if (problem == 0) stages.wrong_ready_snapshot = true;
        if (problem == 1) stages.missing_ready_snapshot = true;
        if (problem == 2) stages.scan_already_enabled = true;
        const auto result = scan.run(MainStartMode::GRAY);
        check(result.disposition == ScanDisposition::RECOVERY_REQUIRED &&
              result.last_phase == ScanPhase::VERIFY_MAIN_READY &&
              stages.calls == 7 && port.headers == 0 && port.bulks == 0 &&
              std::find(stages.events.begin(), stages.events.end(), "start") == stages.events.end(),
              "invalid pre-scan snapshot allowed scan trigger");
    }
    {
        FakeStages stages;
        stages.wrong_snapshot = true;
        FakePort port;
        FakeOutput output;
        const auto plan = fixture_scan_plan(ScanProfile::CAPTURED_CROP, MainStartMode::GRAY);
        ScanPipeline scan(stages, port, output, plan);
        check(scan.run(MainStartMode::GRAY).disposition ==
              ScanDisposition::COMPLETE && port.headers == 1 && output.count != 0,
              "Post-trigger register difference stranded a moving scan");
    }
    {
        FakeStages stages;
        stages.fail_main_snapshot_read = true;
        FakePort port;
        FakeOutput output;
        const auto plan = fixture_scan_plan(ScanProfile::CAPTURED_CROP, MainStartMode::GRAY);
        ScanPipeline scan(stages, port, output, plan);
        check(scan.run(MainStartMode::GRAY).disposition ==
              ScanDisposition::RECOVERY_REQUIRED && port.headers == 0,
              "Failed USB register read after trigger must remain fatal");
    }
    for (int kind = 0; kind != 3; ++kind) {
        FakeStages stages;
        stages.mode = MainStartMode::BINARY;
        FakePort port;
        FakeOutput output;
        const auto plan = fixture_scan_plan(ScanProfile::CAPTURED_CROP, MainStartMode::BINARY);
        ScanPipeline scan(stages, port, output, plan);
        if (kind == 0) port.header_bytes = 4;
        if (kind == 1) port.fail_bulk = true;
        if (kind == 2) output.fail = true;
        const auto result = scan.run(MainStartMode::BINARY);
        check(result.disposition == ScanDisposition::RECOVERY_REQUIRED,
              "post-start error did not require recovery");
        check(stages.calls == 9 && port.headers == 1,
              "home was attempted after uncertain acquisition");
    }
    {
        FakeStages stages;
        FakePort port;
        FakeOutput output;
        const std::atomic<bool> cancel{true};
        ScanPipeline scan(stages, port, output, captured_rgb_plan(), &cancel);
        check(scan.run(MainStartMode::RGB).disposition ==
              ScanDisposition::CANCELLED_BEFORE_MOTION && stages.calls == 0,
              "pre-start cancellation triggered hardware callbacks");
    }
}

void motor_evidence_and_gates()
{
    // Independent literal-mask oracle, including ignored bits of the two
    // status registers. Never infer MTRPWR from MOTORENB or MOTMFLG.
    for (unsigned r40 = 0; r40 < 256; ++r40) {
        for (unsigned r41 = 0; r41 < 256; ++r41) {
            const MotorAuditStatus sample{0x22, 0x48,
                static_cast<std::uint8_t>(r40), static_cast<std::uint8_t>(r41), 0, 0, 0};
            const auto s = sample.controller();
            check(s.motion_flag() == ((r40 & 2) != 0) &&
                  s.data_path_active() == ((r40 & 1) != 0) &&
                  s.motor_enabled() == ((r41 & 1) != 0) &&
                  s.activity_reported() == (((r40 & 3) != 0) || ((r41 & 1) != 0)) &&
                  s.home_reported() == ((r41 & 8) != 0) &&
                  s.power_reported() == ((r41 & 0x80) != 0) &&
                  s.buffer_empty() == ((r41 & 0x40) != 0) &&
                  s.feed_finished() == ((r41 & 0x20) != 0) &&
                  s.frontend_busy() == ((r41 & 2) != 0),
                  "Raw status interpretation changed");
            check(motor_audit_ready_before_motion(sample) ==
                  ((r40 & 3) == 0 && (r41 & 0x8b) == 0x88),
                  "HOME admission mask changed");
            check(motor_audit_ready_before_main(sample) ==
                  ((r40 & 3) == 0 && (r41 & 0x8b) == 0x80),
                  "Main-stage admission mask changed");
        }
    }
    for (unsigned r02 = 0; r02 < 256; ++r02) {
        const MotorAuditStatus sample{0x22, static_cast<std::uint8_t>(r02), 0xf0, 0xd8, 0, 0, 0};
        check(sample.motor_power_enabled() == ((r02 & 0x10) != 0) &&
              sample.auto_home_enabled() == ((r02 & 0x20) != 0) &&
              motor_audit_ready_before_motion(sample) == ((r02 & 0x30) == 0),
              "REG02 phase-power/automatic-return interpretation changed");
    }
    const MotorAuditStatus home = {0x22, 0x48, 0xf0, 0xd8, 0, 0, 0};
    check(motor_audit_ready_before_motion(home), "idle HOME evidence refused");
    MotorAuditStatus invalid = home;
    invalid.reg02 = 0x78;
    check(!motor_audit_ready_before_motion(invalid), "powered motor accepted before motion");
    invalid = home;
    invalid.reg41 = 0xd0;
    check(!motor_audit_ready_before_motion(invalid), "non-HOME accepted before motion");
    invalid = home;
    invalid.reg40 |= 0x02;
    check(!motor_audit_ready_before_motion(invalid), "motor moving accepted");
    invalid = home;
    invalid.valid_words = 1;
    check(!motor_audit_ready_before_motion(invalid), "buffered data accepted");
    invalid = home;
    invalid.feed_steps = 1;
    check(!motor_audit_ready_before_motion(invalid), "nonzero feed count accepted");
    invalid = home;
    invalid.reg41 &= static_cast<std::uint8_t>(~0x80);
    check(!motor_audit_ready_before_motion(invalid), "power marker absent");
    MotorAuditStatus staging = {0x22, 0x30, 0xf0, 0xd0, 0, 12, 0};
    check(motor_audit_ready_before_main(staging), "normal non-HOME staging refused");
    staging.reg41 |= 0x08;
    check(!motor_audit_ready_before_main(staging), "unexpected HOME staging accepted");

    for (int point = 0; point != 2; ++point) {
        FakeStages stages;
        stages.unsafe_status_step = point;
        FakePort port;
        FakeOutput output;
        const auto plan = fixture_scan_plan(ScanProfile::CAPTURED_CROP, MainStartMode::GRAY);
        ScanPipeline scan(stages, port, output, plan);
        const auto result = scan.run(MainStartMode::GRAY);
        check(result.disposition == (point == 0 ? ScanDisposition::BLOCKED_BEFORE_MOTION :
                                                 ScanDisposition::RECOVERY_REQUIRED) &&
              port.headers == 0 && stages.calls == (point == 0 ? 3 : 6),
              "unsafe status permitted main acquisition");
    }
    {
        FakeStages stages;
        stages.fail_status_read = true;
        FakePort port;
        FakeOutput output;
        const auto plan = fixture_scan_plan(ScanProfile::CAPTURED_CROP, MainStartMode::RGB);
        ScanPipeline scan(stages, port, output, plan);
        check(scan.run(MainStartMode::RGB).disposition ==
              ScanDisposition::BLOCKED_BEFORE_MOTION && port.headers == 0,
              "failed status read allowed motor stage");
    }
}
} // namespace

int main()
{
    full_frame(MainStartMode::RGB);
    full_frame(MainStartMode::GRAY);
    full_frame(MainStartMode::BINARY);
    failures();
    motor_evidence_and_gates();
    std::cout << "OPTICBOOK4800_SCAN300_AUDIT_CANDIDATE_OK\n";
}
