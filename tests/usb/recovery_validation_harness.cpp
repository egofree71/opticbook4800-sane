// SPDX-License-Identifier: GPL-2.0-or-later

/** @file @brief Stationary maintenance fixture and normal recovery on synthetic USB. */
#include "../../sane/backend/opticbook4800/opticbook4800_scan_runtime.h"
#include "../sane/scan_plan_fixture.h"
#include "opticbook4800_stationary_incident.h"
#include "../sane/gl845_scan_sim.h"
#include <memory>
using namespace opticbook4800;
using gl845sim::Gl845Sim;
using gl845sim::check;
namespace {
struct SimClock final : LockPositionClock {
    explicit SimClock(const Gl845Sim& device) : sim(device) {}
    std::uint64_t now_ms() override { return sim.elapsed_ms; }
    const Gl845Sim& sim;
};
bool verified = false;
bool stop_boundary(ScanUsbTransactions& usb, ScanMotionJournal& session)
{
    verified = verify_stationary_calibration(usb, session);
    return false;
}
}
int main(int argc, char** argv)
{
    try {
        check(argc == 3, "state directory and scenario required");
        const std::string scenario(argv[2]);
        check(scenario == "normal" || scenario == "shallow" || scenario == "power-cycle", "unknown scenario");
        Gl845Sim device;
        device.set_cold_state(); device.position = -262; device.unacked_write_budget = 7;
        SimClock clock(device);
        {
            ScanJournal::SessionState session;
            ScanJournal journal(argv[1], session, false, true);
            MemoryOutput frame;
            check(acquire_scan(journal, device, frame, fixture_scan_plan(ScanProfile::FULL_PLATEN_300, MainStartMode::RGB),
                   ScanReferencing(&clock), nullptr, stop_boundary) == 1 &&
                  verified && frame.bytes.empty() && device.moves == 3 && device.regs[2] == 0 &&
                  !device.home() && device.hazards.empty() && journal.last_state() == SessionEvent::UNCERTAIN,
                  "did not stop at the verified stationary boundary");
        }
        // A different process has no incident history. Cold admission is mandatory.
        ScanJournal::SessionState fresh;
        ScanJournal journal(argv[1], fresh, false, true);
        const auto writes = device.control_outs;
        int result = 1;
        try { result = recover_home(journal, device, clock); } catch (const std::exception&) {}
        check(result != 0 && device.control_outs == writes, "warm off-HOME was admitted");
        Gl845Sim cold;
        cold.set_cold_state(); cold.position = device.position; cold.unacked_write_budget = 7;
        if (scenario == "shallow") cold.recovery_stop_steps = 30;
        SimClock after(cold);
        check(recover_home(journal, cold, after) == 0 && cold.moves == 1 &&
              cold.position == (scenario == "shallow" ? -30 : -280) && cold.hazards.empty() &&
              journal.last_state() == SessionEvent::RECOVERY_HOMED, "ordinary recovery failed");
        MemoryOutput resumed;
        if (scenario == "power-cycle") {
            // Unlike the retired T2-specific policy, standard cold HOME can reference.
            Gl845Sim reset;
            reset.set_cold_state(); reset.position = cold.position; reset.unacked_write_budget = 7;
            SimClock reset_clock(reset);
            check(journal.record(SessionEvent::HOME_COLD_OBSERVED) &&
                  acquire_scan(journal, reset, resumed, fixture_scan_plan(ScanProfile::FULL_PLATEN_300),
                   ScanReferencing(&reset_clock)) == 0 && reset.home() &&
                  reset.hazards.empty(), "cold HOME after successful recovery did not resume");
        } else {
            cold.unacked_write_budget = 5;
            check(acquire_scan(journal, cold, resumed, fixture_scan_plan(ScanProfile::FULL_PLATEN_300),
                   ScanReferencing(&after)) == 0 && cold.home() && cold.hazards.empty(),
                  "ordinary acquisition after recovery failed");
        }
        check(resumed.bytes.size() == main_start_frame(MainStartMode::RGB, ScanProfile::FULL_PLATEN_300).declared_bytes &&
              journal.last_state() == SessionEvent::SCAN_RESTED, "no complete resumed frame");
        std::cout << "STATIONARY_INCIDENT_RECOVERY_OFFLINE_OK\n";
    } catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
}
