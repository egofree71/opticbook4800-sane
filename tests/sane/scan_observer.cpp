// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Pure fake-port tests for read-only 300-dpi register collection.
 */

#include "opticbook4800_scan_observer.h"
#include "scan_plan_fixture.h"

#include <array>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {
using namespace opticbook4800;

void check(bool condition, const char* reason)
{
    if (!condition) throw std::runtime_error(reason);
}

class FakeReader final : public ScanRegisterReader {
public:
    std::array<std::uint8_t, 256> bytes{};
    std::vector<std::uint8_t> reads;
    int fail_at = -1;
    int change_status_at = -1;

    bool read_register(std::uint8_t address, std::uint8_t& out) override
    {
        const int index = static_cast<int>(reads.size());
        reads.push_back(address);
        if (index == fail_at) return false;
        out = bytes[address];
        if (index == change_status_at) out ^= 0x01;
        return true;
    }
};

void populate(FakeReader& fake, MainStartMode mode, bool ready)
{
    for (const auto& entry : kMainStart300Common)
        fake.bytes[entry.address] = entry.address == 0x01 && ready ? 0x22 : entry.value;
    for (const auto& entry : main_start_mode_bytes(mode))
        fake.bytes[entry.address] = entry.value;
}

void snapshot_tests()
{
    for (MainStartMode mode : {MainStartMode::RGB, MainStartMode::GRAY,
                               MainStartMode::BINARY}) {
        for (bool ready : {false, true}) {
            FakeReader fake;
            populate(fake, mode, ready);
            ScanRegisterObserver observer(fake);
            MainStartSnapshot out;
            const bool ok = ready ? observer.read_main_ready_snapshot(fixture_scan_plan(ScanProfile::CAPTURED_CROP, mode), out) :
                                    observer.read_main_start_snapshot(fixture_scan_plan(ScanProfile::CAPTURED_CROP, mode), out);
            check(ok && fake.reads.size() == 36 &&
                  (ready ? compare_main_ready(out, mode).matches() :
                           compare_main_start(out, mode).matches()),
                  "Mode-specific snapshot not collected correctly");
            std::array<bool, 256> seen{};
            for (std::uint8_t address : fake.reads) {
                check(!seen[address], "Duplicate register read");
                seen[address] = true;
            }
            for (int fail = 0; fail != 36; ++fail) {
                FakeReader broken;
                populate(broken, mode, ready);
                broken.fail_at = fail;
                ScanRegisterObserver failing(broken);
                MainStartSnapshot stale;
                stale.add(0x01, 0xff);
                const bool success = ready ? failing.read_main_ready_snapshot(fixture_scan_plan(ScanProfile::CAPTURED_CROP, mode), stale) :
                                             failing.read_main_start_snapshot(fixture_scan_plan(ScanProfile::CAPTURED_CROP, mode), stale);
                check(!success && !stale.has(0x01) && !stale.has(0x80) &&
                      broken.reads.size() == static_cast<std::size_t>(fail + 1),
                      "Missing register read left stale evidence or continued USB");
            }
        }
    }
    {
        FakeReader fake;
        ScanRegisterObserver observer(fake);
        MainStartSnapshot out;
        auto invalid = fixture_scan_plan();
        invalid.mode = static_cast<MainStartMode>(99);
        check(!observer.read_main_ready_snapshot(invalid, out) &&
              fake.reads.empty(), "Unsupported mode performed reads");
    }
    {
        FakeReader fake;
        populate(fake, MainStartMode::RGB, true);
        fake.bytes[0x39] ^= 0x01;
        ScanRegisterObserver observer(fake);
        MainStartSnapshot out;
        check(observer.read_main_ready_snapshot(captured_rgb_plan(), out) &&
              !compare_main_ready(out, MainStartMode::RGB).matches(),
              "Observer masked a genuine register mismatch");
    }
}

void status_tests()
{
    FakeReader fake;
    fake.bytes[0x01] = 0x22;
    fake.bytes[0x02] = 0x48;
    fake.bytes[0x40] = 0xf0;
    fake.bytes[0x41] = 0xd8;
    ScanRegisterObserver observer(fake);
    MotorAuditStatus status{};
    check(observer.read_motor_audit_status(status) &&
          fake.reads.size() == 16 &&
          motor_audit_ready_before_motion(status),
          "Known idle HOME state was not collected");
    // Nonzero multibyte counters are reconstructed, not silently replaced.
    fake.reads.clear();
    fake.bytes[0x43] = 0x12;
    fake.bytes[0x49] = 0x03;
    fake.bytes[0x4c] = 0x04;
    check(observer.read_motor_audit_status(status) &&
          status.valid_words == 0x120000 && status.feed_steps == 0x0300 &&
          status.scan_lines == 0x0400 && !motor_audit_ready_before_motion(status),
          "Counter decoding or conservative idle gate failed");
    for (int fail = 0; fail != 16; ++fail) {
        FakeReader broken;
        broken.bytes = fake.bytes;
        broken.fail_at = fail;
        ScanRegisterObserver failing(broken);
        MotorAuditStatus stale{0xff, 0xff, 0xff, 0xff, 99, 99, 99};
        check(!failing.read_motor_audit_status(stale) &&
              stale.reg41 == 0 && stale.valid_words == 0 &&
              broken.reads.size() == static_cast<std::size_t>(fail + 1),
              "Partial status read leaked stale evidence");
    }
    // The high bytes are at REG42/48/4B; the trailing bytes are full data.
    FakeReader high;
    high.bytes = fake.bytes;
    high.bytes[0x42] = 0x02;
    high.bytes[0x48] = 0x1f;
    high.bytes[0x4b] = 0x0f;
    ScanRegisterObserver high_reader(high);
    check(high_reader.read_motor_audit_status(status) &&
          status.valid_words == 0x2120000 && status.feed_steps == 0x1f0300 &&
          status.scan_lines == 0x0f0400,
          "High counter bytes incorrectly interpreted as little-endian");
    for (std::uint8_t reg : {0x42, 0x48, 0x4b}) {
        FakeReader bad;
        bad.bytes = fake.bytes;
        bad.bytes[reg] = reg == 0x42 ? 0x01 : (reg == 0x48 ? 0x20 : 0x10);
        ScanRegisterObserver failing(bad);
        MotorAuditStatus out{};
        check(!failing.read_motor_audit_status(out),
              "Reserved high counter bits silently ignored");
    }
    for (int change_at : {14, 15}) {
        FakeReader unstable;
        unstable.bytes = fake.bytes;
        unstable.change_status_at = change_at;
        ScanRegisterObserver reader(unstable);
        MotorAuditStatus out{};
        check(!reader.read_motor_audit_status(out),
              "Changing motor-status sample was accepted");
    }
}
} // namespace

int main()
{
    snapshot_tests();
    status_tests();
    std::cout << "OPTICBOOK4800_SCAN_OBSERVER_OK\n";
}
