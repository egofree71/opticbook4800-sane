// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/** @file @brief Material-first HOME recovery; no diagnostic history is read. */
#include "opticbook4800_scan_runtime.h"
#include "opticbook4800_exception_report.h"
#include "opticbook4800_home_recovery.h"
#if defined(OPTICBOOK4800_ENABLE_HOME_RECOVERY_USB)
namespace opticbook4800 {
int recover_home(ScanJournal& journal, ScanUsbTransactions& usb, LockPositionClock& clock)
{
    ensure(!journal.recovery_since_scan(),
           "Repeated recovery refused in this process");
    TransactionsE1Link link(usb);
    logging::LogStream detail(logging::Level::Debug, "recovery");
    const auto snap = e1core::snapshot(link, detail, "HOME recovery: read-only inspection");
    ensure(inspect_home_recovery(snap) == HomeRecoveryInspection::OFF_HOME_COLD,
           "Recovery requires recognized cold idle state off HOME; no writes sent");
    e1core::require_idle(snap, e1core::IdleBaseline::COLD, e1core::HomeSensor::OFF_HOME);
    ensure(journal.record(SessionEvent::BEGIN_RECOVERY) && journal.record(SessionEvent::E1_APPLY),
           "Session update failed; nothing was sent");
    try {
        e1core::apply_e1_off_home_from_cold(link, detail);
        ensure(journal.record(SessionEvent::E1_READY), "Session update failed after E1");
    } catch (const std::exception& error) {
        diagnostics::note_unless_refusal("recovery", OPTICBOOK4800_SITE);
        journal.record(SessionEvent::RECOVERY_REFUSED_PREPOWER);
        logging::log(logging::Level::Error, "recovery",
                     std::string("E1 off HOME failed: ") + error.what() +
                     "\nNo motor command was sent. Incident remains unresolved. Power off.");
        return 1;
    }

    logging::LogStream recovery_log(logging::Level::Info, "recovery");
    HomeRecovery recovery(usb, journal, clock, recovery_log);
    const auto report = recovery.run();
    char summary[256];
    std::snprintf(summary, sizeof summary, "outcome %s at '%s'; REG0F %u; HOME %d ms, idle %d ms, "
                "FEEDFSH from %d ms, REG41=0x%02X",
                home_recovery_outcome_name(report.outcome),
                report.stage.c_str(), report.move_commands, report.home_ms, report.idle_ms,
                report.feed_finished_ms, static_cast<unsigned>(report.final_reg41));
    logging::log(logging::Level::Info, "recovery", summary);
    if (report.outcome == HomeRecoveryOutcome::HOMED) {
        if (!journal.record(SessionEvent::RECOVERY_HOMED)) {
            logging::log(logging::Level::Error, "recovery",
                         "CRITICAL: HOME recovery completion session update failed. "
                         "Do not reuse the scanner; inspect and reconcile.");
            return 1;
        }

        logging::log(logging::Level::Info, "recovery",
                     "Carriage returned to HOME by a sensor stop; E1 restored and verified.");
        return 0;
    }

    journal.record(report.outcome == HomeRecoveryOutcome::REFUSED_PREPOWER ?
                   SessionEvent::RECOVERY_REFUSED_PREPOWER : SessionEvent::UNCERTAIN);
    logging::log(logging::Level::Error, "recovery",
                 "HOME recovery failed: " + report.reason + "\n" +
                 (report.outcome == HomeRecoveryOutcome::UNCERTAIN ?
                  "The motor was powered. Position: UNCERTAIN. Do NOT rerun; power off and "
                  "inspect at rest. Never move the carriage by hand. Obtain verified physical recovery before further Linux use; see docs/SAFETY.md." :
                  "Refused before motor power (E1 was written). Power off before anything else."));
    return 1;
}
} // namespace opticbook4800
#endif
