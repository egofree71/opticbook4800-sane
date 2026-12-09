// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Offline regression of the restricted RGB 300-dpi setup phases.
 */
#include "../../sane/backend/opticbook4800/opticbook4800_scan_setup.h"
#include "../../sane/backend/opticbook4800/opticbook4800_scan_session_reference.h"
#include "../../sane/backend/opticbook4800/opticbook4800_e1_profile.h"

#include <array>
#include <cstdint>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>

using namespace opticbook4800;

void check(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

struct Fake final : ScanSetupPort, AfeUsbPort {
    std::array<std::uint8_t, 256> registers{};
    std::vector<std::vector<std::uint8_t>> timing_batches;
    std::vector<std::vector<std::uint8_t>> afe_batches;
    unsigned read_count = 0;
    unsigned fail_on_read = 0;
    unsigned fail_on_timing_batch = 0;
    unsigned ignore_timing_batch = 0;
    unsigned fail_on_afe_batch = 0;
    bool busy = false;
    bool missing_status = false;

    Fake()
    {
        for (const auto& entry : kE1RegisterProfile)
            registers[entry.address] = entry.value;
    }
    bool read_register(std::uint8_t address, std::uint8_t& value) override
    {
        ++read_count;
        if (read_count == fail_on_read) return false;
        value = registers[address];
        return true;
    }
    bool read_motor_status(MotorAuditStatus& value) override
    {
        if (missing_status) return false;
        value = {};
        value.reg01 = registers[0x01];
        value.reg02 = registers[0x02];
        value.reg40 = busy ? 0x02 : 0xf0;
        value.reg41 = busy ? 0xd9 : 0xd8;
        return true;
    }
    int write_timing_pairs(const std::uint8_t* pairs, unsigned length) override
    {
        timing_batches.emplace_back(pairs, pairs + length);
        if (timing_batches.size() == fail_on_timing_batch) return -1;
        if (timing_batches.size() == ignore_timing_batch) return static_cast<int>(length);
        for (unsigned i = 0; i < length; i += 2)
            registers[pairs[i]] = pairs[i + 1];
        return static_cast<int>(length);
    }
    int send_afe_batch(const std::uint8_t* pairs, unsigned length,
                       unsigned timeout_ms) override
    {
        if (timeout_ms != 2000 || length != 6) return -1;
        afe_batches.emplace_back(pairs, pairs + length);
        if (afe_batches.size() == fail_on_afe_batch) return -1;
        return 6;
    }
    void establish_windows_session()
    {
        // This fake external owner simulates the already captured session
        // *state*, not an actual or approved USB replay/command sequence.
        const auto session = make_windows300_rgb_session_reference(kE1RegisterProfile);
        for (const auto& pair : session)
            registers[pair.address] = pair.value;
    }
};

void success()
{
    Fake fake;
    ScanSetup setup(fake, fake);
    check(setup.prepare_timing(), "Timing preparation failed");
    check(setup.phase() == ScanSetupPhase::TIMING_READY, "Timing phase");
    check(fake.timing_batches.size() == 3, "Expected three batches");
    check(fake.timing_batches[0] == std::vector<std::uint8_t>({0x06, 0x10}),
          "Mode batch differs from Windows reference");
    check(fake.timing_batches[1] == std::vector<std::uint8_t>({0x38, 0x0d, 0x39, 0xac}),
          "Period batch mismatch");
    check(fake.timing_batches[2] == std::vector<std::uint8_t>({
        0x52, 0x06, 0x53, 0x08, 0x54, 0x0a, 0x55, 0x00, 0x56, 0x02, 0x57, 0x04}),
          "Latch batch mismatch");
    for (const auto& batch : fake.timing_batches)
        for (std::size_t i = 0; i < batch.size(); i += 2)
            check(batch[i] != 0x01 && batch[i] != 0x02 && batch[i] != 0x03 &&
                  batch[i] != 0x0e && batch[i] != 0x0f && batch[i] != 0x6c,
                  "Forbidden timing register");
    fake.establish_windows_session();
    check(setup.initialize_afe(), "AFE initialization failed");
    check(setup.phase() == ScanSetupPhase::AFE_INITIALIZED, "AFE phase");
    check(fake.afe_batches.size() == 8, "Not eight AFE writes");
    for (unsigned i = 0; i < 8; ++i) {
        const auto word = kWindowsAfeInitialWords[i];
        check(fake.afe_batches[i] == std::vector<std::uint8_t>({
            0x51, static_cast<std::uint8_t>(i), 0x3a,
            static_cast<std::uint8_t>(word >> 8), 0x3b,
            static_cast<std::uint8_t>(word)}), "AFE word mismatch");
    }
    check(!setup.prepare_timing() && !setup.initialize_afe(),
          "Should be single use");
    check(fake.afe_batches.size() == 8 && fake.timing_batches.size() == 3,
          "Unexpected retry");
}

void failures()
{
    {
        Fake fake;
        fake.registers[0x02] = 0x78;
        ScanSetup setup(fake, fake);
        check(!setup.prepare_timing() && fake.timing_batches.empty(),
              "Motor-active entry must reject without writes");
    }
    {
        Fake fake;
        fake.registers[0x04] = 0x2a;
        ScanSetup setup(fake, fake);
        check(!setup.prepare_timing() && fake.timing_batches.empty(),
              "Wrong AFE mode must block timing before writes");
    }
    {
        Fake fake;
        fake.busy = true;
        ScanSetup setup(fake, fake);
        check(!setup.prepare_timing() && fake.timing_batches.empty(),
              "Busy entry must reject without writes");
    }
    {
        Fake fake;
        fake.fail_on_read = 4;
        ScanSetup setup(fake, fake);
        check(!setup.prepare_timing() && fake.timing_batches.empty(),
              "Missing read must reject without writes");
    }
    {
        Fake fake;
        fake.fail_on_timing_batch = 2;
        ScanSetup setup(fake, fake);
        check(!setup.prepare_timing() && setup.write_attempted() &&
              fake.timing_batches.size() == 2 &&
              setup.phase() == ScanSetupPhase::FAILED &&
              !setup.prepare_timing() && fake.timing_batches.size() == 2,
              "Ambiguous batch must latch failure without replay");
    }
    {
        Fake fake;
        fake.ignore_timing_batch = 1;
        ScanSetup setup(fake, fake);
        check(!setup.prepare_timing() && fake.timing_batches.size() == 1 &&
              setup.phase() == ScanSetupPhase::FAILED,
              "Accepted-but-not-applied timing write must stop the sequence");
    }
    {
        Fake fake;
        ScanSetup setup(fake, fake);
        check(setup.prepare_timing(), "Expected timing stage");
        check(!setup.initialize_afe() && fake.afe_batches.empty() &&
              setup.phase() == ScanSetupPhase::FAILED,
              "Partial timing must not permit AFE initialization");
    }
    {
        Fake fake;
        ScanSetup setup(fake, fake);
        check(setup.prepare_timing(), "Expected timing stage");
        fake.establish_windows_session();
        fake.busy = true;
        check(!setup.initialize_afe() && fake.afe_batches.empty(),
              "Active controller must block AFE words");
    }
    {
        Fake fake;
        ScanSetup setup(fake, fake);
        check(setup.prepare_timing(), "Expected timing stage");
        fake.establish_windows_session();
        fake.fail_on_afe_batch = 4;
        check(!setup.initialize_afe() && fake.afe_batches.size() == 4 &&
              setup.phase() == ScanSetupPhase::FAILED &&
              !setup.initialize_afe() && fake.afe_batches.size() == 4,
              "Short AFE transfer must latch failure without replay");
    }
    {
        Fake fake;
        fake.missing_status = true;
        ScanSetup setup(fake, fake);
        check(!setup.prepare_timing() && fake.timing_batches.empty(),
              "Missing status must block timing writes");
    }
}

int main()
{
    try {
        success();
        failures();
        std::puts("OPTICBOOK4800_SCAN_SETUP_OK");
    } catch (const std::exception& e) {
        std::fprintf(stderr, "SCAN300 SETUP ERROR: %s\n", e.what());
        return 1;
    }
    return 0;
}
