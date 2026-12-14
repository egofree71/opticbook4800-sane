// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/** @file @brief Journaled preparation, referenced acquisition and terminal disposition. */
#include "opticbook4800_registers.h"
#include "opticbook4800_scan_runtime.h"

// Without any motorized gate this unit is empty (offline unit tests link the
// whole source list). With one, only the standard combination is accepted.
#if defined(OPTICBOOK4800_SCAN300_ANY_USB)
#if !defined(OPTICBOOK4800_STANDARD_RUNTIME)
#error "The acquisition runtime is built only with the standard full-platen, LockPosition and successive-scan gates"
#endif

namespace opticbook4800 {

void MemoryOutput::prepare_exact(std::size_t count)
{
    ensure(count != 0 && bytes.empty(), "Invalid frame allocation");
    bytes.resize(count);
    exact_budget_ = count;
    exact_written_ = 0;
}

bool MemoryOutput::exact_complete() const noexcept
{
    return exact_budget_ != 0 && written() == exact_budget_;
}

bool MemoryOutput::write(const std::uint8_t* data, std::size_t size)
{
    if (exact_budget_ != 0) {
        const auto offset = exact_written_.load(std::memory_order_relaxed);
        if (!data || size > exact_budget_ - offset) return false;
        std::copy_n(data, size, bytes.data() + offset);
        exact_written_.store(offset + size, std::memory_order_release);
        return true;
    }

    bytes.insert(bytes.end(), data, data + size);
    return true;
}

Prepared prepare_e1(ScanJournal& journal, ScanUsbTransactions& usb,
                    bool require_idle_e1_kept)
{
    TransactionsE1Link link(usb);
    bool wrote = false;
    bool begun = false;
    // Register dumps and write progress are debug detail; the E1 helpers mark
    // their few decisive lines as information.
    logging::LogStream detail(logging::Level::Debug, "e1");
    try {
        // The first snapshot is entirely read-only and the shared lock is held.
        // Do not erase a rested session's provenance on a transport failure
        // here. Every subsequent path retains the session transition boundary.
        const auto snap = e1core::snapshot(link, detail, "Scanner state at start (read-only)");
        if (!journal.record(SessionEvent::BEGIN_SCAN)) {
            logging::log(logging::Level::Error, "scan",
                         "Session update failed before scan; no hardware write sent.");
            return Prepared::TERMINAL;
        }

        begun = true;
        e1core::require_idle(snap, e1core::IdleBaseline::ANY);
        const auto state = e1core::classify_snapshot(snap);
        const bool idle_e1 = e1core::matches_e1_any_feed_flag(snap);
        // UNKNOWN is the real hardware classification of any register state that
        // is neither cold nor our own idle signature. Say what it was recognized
        // as, without replacing it.
        std::string context;
        if (state == e1core::E1State::UNKNOWN) {
            if (idle_e1)
                context = " (idle E1 state kept from the previous session)";
            else if (e1core::matches_rested_session(snap, e1core::RestedEnd::COMPLETED))
                context = " (registers match the rested end of a completed previous session)";
            else if (e1core::matches_rested_session(snap, e1core::RestedEnd::CANCELLED))
                context = " (registers match the rested end of a cancelled previous session)";
        }
        logging::log(logging::Level::Info, "e1",
                     std::string("classification: ") + e1core::e1_state_name(state) + context);
        if (require_idle_e1_kept && !idle_e1) {
            // The registers left by our verified LockPosition did not survive:
            // power cycle (COLD) or another driver session (UNKNOWN). The
            // carriage may have moved since; its origin is not established.
            journal.record(SessionEvent::ABORTED_PREPOWER);
            logging::log(logging::Level::Error, "e1",
                         "Refused before any write: the scanner is no longer in the idle E1 "
                         "state left by the last LockPosition (power cycle or another driver "
                         "since). The carriage position is not established. See "
                         "docs/SAFETY.md, LockPosition.");
            return Prepared::TERMINAL;
        }

        // A bounded shallow return can leave FEEDFSH set in otherwise
        // identical idle E1. No reinitialization or new origin is inferred.
        if (state == e1core::E1State::UNKNOWN && idle_e1) {
            e1core::check_afe_preflight(link);
            if (!e1core::counters_zero(link) || !journal.record(SessionEvent::E1_KEPT)) return Prepared::TERMINAL;
            return Prepared::READY;
        }

        if (state == e1core::E1State::UNKNOWN) {
            // Fresh process: recognize the actual rested register signature.
            bool rested = e1core::matches_rested_session(snap, e1core::RestedEnd::COMPLETED);
            const bool cancelled =
                !rested && e1core::matches_rested_session(snap, e1core::RestedEnd::CANCELLED);
            rested = rested || cancelled;
            if (rested) {
                if (!journal.record(SessionEvent::E1_REAPPLY)) {
                    logging::log(logging::Level::Error, "e1",
                                 "Session update failed before E1; nothing written.");
                    return Prepared::TERMINAL;
                }

                e1core::reapply_e1_on_rested_session(
                    link, detail, &wrote,
                    cancelled ? e1core::RestedEnd::CANCELLED : e1core::RestedEnd::COMPLETED);
                if (!journal.record(SessionEvent::E1_REAPPLIED)) {
                    journal.record(SessionEvent::E1_FAILED);
                    logging::log(logging::Level::Error, "e1",
                                 "CRITICAL: session update failed after E1.");
                    return Prepared::TERMINAL;
                }

                logging::log(logging::Level::Info, "e1",
                             "E1 state: ready (rested session reused without power cycle).");
                logging::log(logging::Level::Info, "e1",
                             "Mechanical origin: NOT referenced (automatic-return parking "
                             "behind the HOME edge; LockPosition not yet run).");
                return Prepared::READY;
            }

            logging::log(logging::Level::Error, "e1",
                         "Unknown or partial controller state: nothing written.");
            journal.record(SessionEvent::ABORTED_PREPOWER);
            return Prepared::TERMINAL;
        }

        if (state == e1core::E1State::COLD && !journal.record(SessionEvent::E1_APPLY)) {
            logging::log(logging::Level::Error, "e1",
                         "Session update failed before E1; nothing written.");
            return Prepared::TERMINAL;
        }

        // The unchanged shared decision re-reads and re-checks the state.
        const auto done = e1core::ensure_e1_ready(link, detail, &wrote);
        if (!journal.record(done == e1core::E1Preparation::APPLIED_FROM_COLD ?
                            SessionEvent::E1_READY : SessionEvent::E1_KEPT)) {
            journal.record(SessionEvent::E1_FAILED);
            logging::log(logging::Level::Error, "e1",
                         "CRITICAL: session update failed after E1.");
            return Prepared::TERMINAL;
        }

        if (!e1core::counters_zero(link)) {
            journal.record(SessionEvent::ABORTED_PREPOWER);
            logging::log(logging::Level::Error, "e1",
                         "Counters are not zero in the idle E1 state; refused.");
            return Prepared::TERMINAL;
        }

        logging::log(logging::Level::Info, "e1",
                     std::string("E1 state: ready (") +
                     (done == e1core::E1Preparation::APPLIED_FROM_COLD ?
                      "applied from cold" : "already initialized, kept") + ").");
        logging::log(logging::Level::Info, "e1",
                     "Mechanical origin: NOT referenced (carriage at the previous parking "
                     "position behind the HOME edge; LockPosition not run).");
        return Prepared::READY;
    } catch (const std::exception& error) {
        diagnostics::note_unless_refusal("e1", OPTICBOOK4800_SITE);
        logging::log(logging::Level::Error, "e1",
                     std::string("E1 preparation ") + (wrote ? "FAILED" : "refused") + ": " +
                     error.what());
        if (!begun) {
            logging::log(logging::Level::Error, "e1",
                         "Initial read-only inspection failed; session state unchanged. "
                         "No hardware write sent. Retry after restoring the connection.");
        } else if (wrote) {
            journal.record(SessionEvent::E1_FAILED);
            logging::log(logging::Level::Error, "e1",
                         "E1 initialization failed after writes. Inspect at rest. "
                         "No automatic retry; power-cycle only at rest. The next standard "
                         "scan checks the live controller state.");
        } else {
            journal.record(SessionEvent::ABORTED_PREPOWER);
        }

        return Prepared::TERMINAL;
    }
}

Prepared run_lock_position(ScanJournal& journal, ScanUsbTransactions& usb,
                           LockPositionClock& clock, LockPositionReport* result)
{
    // Register traces are debug detail; the outcome line below is the summary
    // and the operator notes and alerts are marked by their own level.
    logging::LogStream lock_log(logging::Level::Debug, "lock");
    LockPosition lock(usb, journal, clock, lock_log, ShallowReturn::ACCEPTED);
    const auto report = lock.run();
    if (result) *result = report;
    char outcome[240];
    std::snprintf(outcome, sizeof outcome,
                  "outcome %s at '%s'; REG0F %u; forward release %d ms, "
                  "idle %d ms; reverse HOME %d ms, idle %d ms, REG41=0x%02X",
                  lock_outcome_name(report.outcome), report.stage.c_str(),
                  report.move_commands, report.forward_release_ms, report.forward_idle_ms,
                  report.reverse_home_ms, report.reverse_idle_ms,
                  static_cast<unsigned>(report.reverse_final_reg41));
    logging::log(logging::Level::Info, "lock", outcome);
    if (report.outcome == LockPositionOutcome::HOMED) {
        logging::log(logging::Level::Info, "lock", report.shallow_count_return ?
            "Mechanical origin: bounded shallow HOME return." :
            "Mechanical origin: REFERENCED by the HOME sensor stop (LockPosition).");
        return Prepared::READY;
    }

    logging::log(logging::Level::Error, "lock", "LockPosition failed: " + report.reason);
    if (report.outcome == LockPositionOutcome::REFUSED_PREPOWER) {
        journal.record(SessionEvent::ABORTED_PREPOWER);
        logging::log(logging::Level::Error, "lock",
                     "Refused before any write; the carriage was not moved.");
    } else if (report.outcome == LockPositionOutcome::ABORTED_LAMP) {
        journal.record(SessionEvent::LOCK_ABORTED);
        logging::log(logging::Level::Error, "lock",
                     "Stopped before phase power; the lamp may be on. Check HOME and "
                     "power-cycle at rest before requesting another standard scan.");
    } else {
        journal.record(SessionEvent::UNCERTAIN);
        print_lock_uncertain();
    }

    return Prepared::TERMINAL;
}

ReferencingDecision referencing_decision(const ScanJournal& journal)
{
    // A newly observed cold HOME or recovery always references. A verified
    // same-process LockPosition stop may keep its origin only with live E1.
    if (journal.carriage_at_lock_stop() && (journal.last_state() == SessionEvent::LOCK_RESTED ||
                                           journal.last_state() == SessionEvent::ABORTED_PREPOWER))
        return ReferencingDecision::KEEP_ORIGIN_IF_IDLE_E1;
    return ReferencingDecision::RUN_LOCK_POSITION;
}

void credit_lock_lamp_time(BoundedScanUsbPort& port, const LockPositionReport& lock,
                           LockPositionClock& clock)
{
    if (lock.outcome != LockPositionOutcome::HOMED || lock.lamp_lit_ms < 0) return;

    // The single "[lamp] calibration lead" line reports the credit retained.
    port.credit_lamp_warmup(static_cast<unsigned>(lock.lamp_lit_ms), lock.lamp_off_at_ms, clock);
}

/**
 * Reports once the unexpected exception, if any, that a component turned into
 * a refusal, with the phase that failed and the last session event. The
 * persistent log is attached: the journal is alive.
 */
static void report_component_exception(const ScanResult& result, const ScanJournal& journal) noexcept
{
    const SessionEvent last = journal.last_state();
    diagnostics::report_recorded_exception(scan_phase_name(result.last_phase),
                                           last == SessionEvent::NONE ? nullptr : event_name(last));
}

int acquire_scan(ScanJournal& journal, ScanUsbTransactions& usb,
                 MemoryOutput& output, const ScanPlan& plan, ScanReferencing referencing,
                 const std::atomic<bool>* early_cancel, StationaryBoundaryObserver stationary_boundary,
                 const CalibrationResult* cached, CalibrationResult* completed,
                 const ImageCompleteObserver& observer)
{
    const auto area = plan.area;
    const auto image = plan.mode;
    // Exceptions recorded by the components belong to one acquisition.
    diagnostics::clear_recorded_exception();
    logging::log(logging::Level::Info, "scan", std::string("Backend revision: ") + kScanRevision);
    logging::log(logging::Level::Info, "scan", "Acquisition window: raw origin " +
        std::to_string(plan.raw_x0) + "," + std::to_string(plan.raw_y0) +
        ", width " + std::to_string(plan.frame.width_pixels) +
        ", LINCNT " + std::to_string(plan.frame.raw_lines) +
        ", feeds calibrated/direct " + std::to_string(plan.position_steps) + "/" +
        std::to_string(plan.direct_steps) + " quarter-steps");

    // Before any journal record or USB request: the port refuses other modes
    // only at its powered preflight, after E1 and a possible LockPosition.
    ensure(image == MainStartMode::RGB ||
           (image == MainStartMode::GRAY && full_platen(area)),
           "Hardware gray is implemented for the full platen only; nothing was sent");
    ensure(journal.clear_to_start(), "Previous session requires physical inspection");
    if (completed) *completed = CalibrationResult{};
    ensure(!cached || (journal.last_state() == SessionEvent::SCAN_RESTED &&
                       cached->area == area && cached->mode == image &&
                       supports_calibration_reuse(area, image)),
           "Cached calibration requires a matching completed session");
    ensure(referencing.clock, "LockPosition clock required");
    const bool keep_origin =
        referencing_decision(journal) == ReferencingDecision::KEEP_ORIGIN_IF_IDLE_E1;
    if (early_cancel && early_cancel->load()) return 2;

    // A failed read-only snapshot leaves the prior in-memory state unchanged.
    if (prepare_e1(journal, usb, keep_origin) != Prepared::READY) return 1;
    if (early_cancel && early_cancel->load()) {
        return journal.record(keep_origin ? SessionEvent::LOCK_RESTED :
                              SessionEvent::ABORTED_PREPOWER) ? 2 : 1;
    }

    LockPositionReport lock_report;
    if (keep_origin)
        logging::log(logging::Level::Info, "lock",
                     "Mechanical origin: KEPT from the last LockPosition (LOCK_RESTED, and "
                     "the idle E1 state it left was read again: no power cycle and no "
                     "other driver since). LockPosition not repeated.");
    else if (run_lock_position(journal, usb, *referencing.clock, &lock_report) !=
                 Prepared::READY) return 1;
    if (early_cancel && early_cancel->load() &&
        (keep_origin || journal.lock_homed_recorded()))
        return journal.record(SessionEvent::LOCK_RESTED) ? 2 : 1;

    BoundedScanUsbPort port(usb, journal, plan, stationary_boundary);
    credit_lock_lamp_time(port, lock_report, *referencing.clock);
    ScanSetup setup(port, port, session_profile(area));
    RgbAfeFeedback feedback(area);
    ScanOwner owner(port, setup, feedback, plan, cached);

    if (cached) logging::log(logging::Level::Info, "scan", "Calibration: reused (final AFE and shading kept)");

    ScanPipeline pipeline(owner, port, output, plan, early_cancel);
    const ScanResult result = pipeline.run(image, observer);
    const auto lamp = port.lamp_lead();
    char report[200];
    if (lamp.pause_ms >= 0) {
        std::snprintf(report, sizeof report, "calibration lead: credit %u ms, dark %d ms, "
                      "relit %d ms, pause %d ms", lamp.credit_ms, lamp.dark_ms, lamp.relit_ms,
                      lamp.pause_ms);
        logging::log(logging::Level::Info, "lamp", report);
    }

    // Reports go to the logger (stderr), never to stdout: a SANE frontend may
    // be writing the image there.
    const char* const image_state =
        result.disposition == ScanDisposition::COMPLETE ? "complete" :
        result.disposition == ScanDisposition::CANCELLED_RESTED ? "interrupted" : "incomplete";
    if (result.image_bytes != 0 || result.disposition == ScanDisposition::COMPLETE) {
        const unsigned long long bytes = static_cast<unsigned long long>(result.image_bytes);
        std::snprintf(report, sizeof report, result.disposition == ScanDisposition::COMPLETE ?
                      "Image acquisition %s: %llu bytes" : "Image acquisition %s after %llu bytes",
                      image_state, bytes);
        logging::log(logging::Level::Info, "scan", report);
    }
    std::snprintf(report, sizeof report, "Final phase %s; REG0F commands %u",
                  scan_phase_name(result.last_phase), port.move_commands());
    logging::log(logging::Level::Debug, "scan", report);
    if (!cached) {
        // The gains of a calibration that stopped early are only values reached so far.
        const bool calibrated = owner.calibration().phase() == CalibrationPhase::COMPLETE;
        // Report independent causes, including limits latched in an earlier
        // offset probe. A gain ceiling is not the same as ADC clipping.
        static const char* const channels[] = {"-", "R", "G", "RG", "B", "RB", "GB", "RGB"};
        char calibration_report[384];
        const auto& white = feedback.white_levels();
        std::snprintf(calibration_report, sizeof calibration_report,
                  "Calibration: %s; AFE gains %u %u %u, offsets %d %d %d; "
                  "white peaks at gain 0 (RGB; 0 if unavailable): %u %u %u; "
                  "gain target beyond PGA maximum: %s; white saturated at minimum gain: %s; "
                  "offset out of range: %s%s",
                  calibrated ? "performed" : "not completed",
                  feedback.gains()[0], feedback.gains()[1], feedback.gains()[2],
                  feedback.offsets()[0], feedback.offsets()[1], feedback.offsets()[2],
                  white[0], white[1], white[2], channels[feedback.gain_limit_mask()],
                  channels[feedback.white_saturation_mask()], channels[feedback.offset_limit_mask()],
                  feedback.has_quality_risk() ? " (image quality may be affected)" : "");
        logging::log(feedback.has_quality_risk() ? logging::Level::Warning : logging::Level::Info,
                     "scan", calibration_report);
    }

    if (result.disposition == ScanDisposition::COMPLETE) {
        if (!cached && completed && supports_calibration_reuse(area, image) &&
            !feedback.has_quality_risk() && owner.calibration().phase() == CalibrationPhase::COMPLETE) {
            // A gain ceiling alone leaves the measured shading usable. Keep
            // all other completion and live-admission requirements unchanged.
            completed->area = area;
            completed->mode = image;
            completed->afe = feedback.final_words();
            completed->shading = owner.take_calibration_table();
        }

        return 0;
    }

    if (result.disposition == ScanDisposition::CANCELLED_RESTED) return 2;
    if (result.disposition == ScanDisposition::IMAGE_CALLBACK_FAILED_RESTED) {
        report_component_exception(result, journal);
        logging::log(logging::Level::Error, "scan",
                     "Host image callback failed; scanner returned and rested.");
        return 1;
    }

    if (early_cancel && result.disposition == ScanDisposition::CANCELLED_BEFORE_MOTION)
        return journal.record(journal.carriage_at_lock_stop() ? SessionEvent::LOCK_RESTED :
                              SessionEvent::ABORTED_PREPOWER) ? 2 : 1;

    // An unexpected exception that a component turned into a refusal comes
    // first: it is the likeliest cause of what the diagnostics then list.
    report_component_exception(result, journal);
    // Diagnostics must never prevent the final journal record below.
    try {
        logging::log(logging::Level::Error, "diag",
                     scan_failure_diagnostics(result, port, owner.calibration(), owner, setup,
                                              feedback));
    } catch (...) {
        diagnostics::ExceptionText text;
        text.capture_current(OPTICBOOK4800_SITE);
        logging::log_text(logging::Level::Error, "diag", text.c_str(),
                          "failure diagnostics could not be formatted: ");
    }

    if (!journal.motor_event_recorded()) {
        // Same state either way: the scan session never powered the motor.
        // After a LockPosition of this run (LOCK_HOMED precedes it in the
        // journal) the carriage DID move, then stopped on the HOME sensor.
        journal.record(SessionEvent::ABORTED_PREPOWER);

        if (journal.lock_homed_recorded())
            logging::log(logging::Level::Error, "scan",
                         "Stopped before the scan session powered the motor (no SESSION_POWERED).\n"
                         "This run's LockPosition DID move the carriage; it ended on the HOME "
                         "sensor (LOCK_HOMED). No movement was commanded after that.\n"
                         "Power-cycle the scanner (lamp and registers may have changed) and check "
                         "HOME visually. The next standard scan checks the live state "
                         "and performs the appropriate referencing path.");
        else
            logging::log(logging::Level::Error, "scan",
                         "Stopped before the motor was powered. The carriage was not moved.\n"
                         "Power-cycle the scanner (lamp and registers may have changed).");
        return 1;
    }

    // A failed command/status read cannot establish a bounded position.
    // Record that fact before UNCERTAIN; never infer a position from a SENT event.
    if (journal.record(SessionEvent::POSITION_UNVERIFIED)) journal.record(SessionEvent::UNCERTAIN);
    print_uncertain();
    return 1;
}

} // namespace opticbook4800

#endif // OPTICBOOK4800_SCAN300_ANY_USB
