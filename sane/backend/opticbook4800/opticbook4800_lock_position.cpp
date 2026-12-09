// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/** @file @brief Bounded mechanical referencing. */
#include "opticbook4800_exception_report.h"
#include "opticbook4800_registers.h"
#include "opticbook4800_usb_protocol.h"
#include "opticbook4800_build_gates.h"
#if defined(OPTICBOOK4800_ENABLE_LOCK_POSITION_USB)
#include "opticbook4800_lock_position.h"
#include "opticbook4800_reference_io.h"

#include <algorithm>

namespace opticbook4800 {

using reference_io::require;

LockPositionReport LockPosition::run()
{
    LockPositionReport report;
    if (used_) {
        report.reason = "LockPosition instance already used";
        return report;
    }

    used_ = true;
    report_ = &report;
    try {
        check_constants();

        stage("preflight");
        preflight();                     // reads only

        stage("lamp on");
        record(SessionEvent::LOCK_BEGIN);
        phase_ = Phase::WRITES;
        write_checked(gl845::REG_0x03, gl845::kLampOnControl);  // Observed on vendor and Linux paths.
        lamp_on_at_ms_ = clock_.now_ms();
        steady_idle(true, -1);

        stage("phase power at HOME");
        record(SessionEvent::LOCK_POWER);            // before MTRPWR
        phase_ = Phase::POWERED;
        write_checked(gl845::REG_0x02, 0x18);
        steady_idle(true, -1);           // HOME, motor idle while powered

        stage("forward preparation");
        set_feed(kLockForwardQuarterSteps, 0x00, 0x01, 0x68);
        load_tables();
        steady_idle(true, -1);

        stage("forward movement");
        record(SessionEvent::LOCK_FWD_SENT);         // before REG0F
        move();
        wait_forward();
        record(SessionEvent::LOCK_FWD_IDLE);
        note_start_depth();

        stage("reverse preparation");
        require(!read_status().home_reported(), "Reverse from HOME forbidden");
        write_checked(gl845::REG_0x02, 0x1c);
        set_reverse_feed();
        steady_idle(false, -1);

        stage("reverse movement");
        record(SessionEvent::LOCK_REV_SENT);         // before REG0F
        move();
        wait_reverse();
        steady_idle(true, report.shallow_count_return ? 1 : 0, true);
        record(SessionEvent::LOCK_REV_HOME);

        stage("E1 restoration at HOME");
        restore_e1();

        stage("post-referencing verification");
        verify_restored();
        if (report.shallow_count_return) record(SessionEvent::LOCK_SHALLOW_HOMED);
        else record(SessionEvent::LOCK_HOMED);
        report.outcome = LockPositionOutcome::HOMED;
        report.stage = "complete";
    } catch (const std::runtime_error& error) {
        // The procedure reports its refusals and its USB failures by exception:
        // the message is the cause.
        diagnostics::assign_text(report.reason, error.what());
        report.outcome = failure_outcome();
    } catch (...) {
        // Any other exception is unexpected: keep its type and catch site.
        diagnostics::ExceptionText text;
        text.capture_current(OPTICBOOK4800_SITE);
        diagnostics::assign_text(report.reason, text.c_str());
        report.outcome = failure_outcome();
    }

    report.move_commands = moves_;
    report_ = nullptr;
    return report;
}

LockPositionOutcome LockPosition::failure_outcome() const noexcept
{
    switch (phase_) {
        case Phase::READ_ONLY: return LockPositionOutcome::REFUSED_PREPOWER;
        case Phase::WRITES: return LockPositionOutcome::ABORTED_LAMP;
        case Phase::POWERED: break;
    }

    return LockPositionOutcome::UNCERTAIN;
}

void LockPosition::check_constants()
{
    // Fail closed if the shared split helper or a constant is edited.
    const auto forward = split_motor_feed(kLockForwardQuarterSteps, 0x04);
    const auto windows = split_motor_feed(kWindowsLockReverseQuarterSteps, 0x04);

    // S = FEEDL + 2 x X x REG6A with X=4 (REG9D=0x04): the reverse's
    // programmed total must equal the forward's, never exceed it.
    require(forward.reg6a == 0xff && forward.feedl == 360 &&
            windows.reg6a == 0xff && windows.feedl == 14760 &&
            kLockReverseQuarterSteps == kLockForwardQuarterSteps &&
            kLockReverseFeedl + 8u * kLockReverseRamp == kLockReverseQuarterSteps &&
            4u * kLockReverseRamp < kLockForwardQuarterSteps / 2,
            "LockPosition feed constants changed");
}

void LockPosition::record(SessionEvent event)
{
    // ScanMotionJournal::record() is noexcept: a failure is its false result.
    const bool ok = journal_.record(event);
    require(ok, std::string("Journal write failed before ") + event_name(event) +
                "; nothing further sent");
}

void LockPosition::write(std::uint8_t address, std::uint8_t value)
{
    const bool lamp = address == gl845::REG_0x03 && (value == 0x10 || value == 0x00);
    const bool motor = address == gl845::REG_0x02 &&
                       (value == 0x18 || value == 0x1c || value == 0x48);
    const bool feed = (address == gl845::REG_FEEDL && value == 0x00) ||
                      (address == gl845::REG_FEEDL_MID && (value == 0x01 || value == 0x07 || value == 0x00)) ||
                      (address == gl845::REG_FEEDL_LOW && (value == 0x68 || value == 0xd8 || value == 0x01));
    const bool fast = address == gl845::REG_0x6A &&
                      (value == 0xff || value == kLockReverseRamp || value == 0x04);
    const bool move = address == gl845::REG_0x0F && value == 0x01;
    const bool clear = address == gl845::REG_0x0D && value == 0x04;
    require(lamp || motor || feed || fast || move || clear,
            "Register write outside the LockPosition allowlist");
    if (move) {
        require(moves_ < 2, "Third REG0F refused");
        ++moves_;                        // counted when attempted, even if ambiguous
    }

    reference_io::write_acknowledged_pair(usb_, address, value);
}

void LockPosition::write_checked(std::uint8_t address, std::uint8_t value)
{
    write(address, value);
    reference_io::expect_register(usb_, address, value);
}

LockPosition::Status LockPosition::read_status()
{
    return reference_io::read_status(usb_);
}

void LockPosition::steady_idle(bool home, int feed_finished, bool after_move)
{
    // A new motion completion still gets the full settling confirmation.
    // Between completed moves the exclusive owner has not commanded motion;
    // a fresh status at each boundary suffices (Windows has no 200-ms wait).
    // Software policy: preserve the three paced observations after a move.
    constexpr int kPostReferenceSamples = 3;
    reference_io::steady_idle(usb_, home, feed_finished, after_move ? kPostReferenceSamples : 1);
}

void LockPosition::preflight()
{
    // Require the complete E1 profile, zero NODECEL/table routing and
    // counters, and HOME/idle.
    // FEEDFSH may still be set after a previous session (Windows reads
    // REG41=0xF8 there); a new feed clears it (Windows forward: 0xDD).
    reference_io::expect_idle_e1_registers(usb_, e1core::HomeSensor::AT_HOME);
    steady_idle(true, -1);
}

void LockPosition::set_feed(std::uint32_t quarter_steps, std::uint8_t r3d, std::uint8_t r3e,
                  std::uint8_t r3f)
{
    const auto feed = split_motor_feed(quarter_steps, 0x04);
    require(feed.reg6a == 0xff && (feed.feedl >> 16) == r3d &&
            ((feed.feedl >> 8) & 0xff) == r3e && (feed.feedl & 0xff) == r3f,
            "Feed split differs from the reviewed constant");
    write_checked(gl845::REG_FEEDL, r3d);
    write_checked(gl845::REG_FEEDL_MID, r3e);
    write_checked(gl845::REG_FEEDL_LOW, r3f);
    write_checked(gl845::REG_0x6A, 0xff);
}

void LockPosition::set_reverse_feed()
{
    // Equal programmed length, short ramp (see the file comment).
    write_checked(gl845::REG_FEEDL, static_cast<std::uint8_t>(kLockReverseFeedl >> 16));
    write_checked(gl845::REG_FEEDL_MID, static_cast<std::uint8_t>(kLockReverseFeedl >> 8));
    write_checked(gl845::REG_FEEDL_LOW, static_cast<std::uint8_t>(kLockReverseFeedl));
    write_checked(gl845::REG_0x6A, kLockReverseRamp);
}

void LockPosition::load_tables()
{
    // Windows loads only slots 3/4 (LOCK). Slots 0-2 receive the SLOW
    // curve as in the verified Linux sequence (no stale table RAM).
    reference_io::load_motor_tables(usb_, MotorCurveKind::LOCK,
                                    "AHB address/size outside the LockPosition allowlist");
}

unsigned LockPosition::elapsed_since(std::uint64_t start)
{
    const auto now = clock_.now_ms();
    require(now >= start, "Monotonic clock moved backwards");
    return static_cast<unsigned>(now - start);
}

void LockPosition::trace(bool reverse, unsigned elapsed, const Status& status, bool force)
{
    if (report_->trace.size() < 512)
        report_->trace.push_back({reverse, elapsed, status.r40, status.r41});
    if (force || status.r41 != last_logged_) {
        char text[96];
        std::snprintf(text, sizeof text, "%s +%u ms REG40=0x%02X REG41=0x%02X\n",
                      reverse ? "reverse" : "forward", elapsed,
                      static_cast<unsigned>(status.r40),
                      static_cast<unsigned>(status.r41));
        log_ << text << std::flush;
        last_logged_ = status.r41;
    }
}

void LockPosition::wait_forward()
{
    const auto start = clock_.now_ms();
    bool released = false, finished = false, motion = false;
    last_logged_ = 0xff00;
    for (unsigned poll = 0; poll < kLockMovePolls; ++poll) {
        const auto elapsed = elapsed_since(start);
        if (elapsed > kLockMoveDeadlineMs) break;
        const auto status = read_status();
        trace(false, elapsed, status, poll == 0);
        motion = motion || status.activity_reported();
        if (!status.home_reported() && !released) {
            released = true;
            report_->forward_release_ms = static_cast<int>(elapsed);
        }

        if (released && status.home_reported())
            throw std::runtime_error("HOME asserted again during the forward move");
        // Counted only once HOME is released: a stale flag from a
        // previous session cannot satisfy the forward acceptance.
        if (released) finished = finished || status.feed_finished();
        if (motion && released && finished && !status.activity_reported() && !status.home_reported()) {
            report_->forward_idle_ms = static_cast<int>(elapsed);
            require(report_->forward_release_ms >= static_cast<int>(kForwardReleaseMinMs) &&
                    report_->forward_release_ms <= static_cast<int>(kForwardReleaseMaxMs),
                    "Unexpected HOME release time during the forward move");
            steady_idle(false, 1, true);
            return;
        }

        usb_.pause_ms(kLockPollMs);
    }

    throw std::runtime_error("Forward move did not reach passive idle before its deadline");
}

void LockPosition::note_start_depth()
{
    if (report_->forward_release_ms < 0 ||
        report_->forward_release_ms >= static_cast<int>(kShallowStartReleaseMs)) return;
    report_->shallow_start = true;
    log_ << logging::as_info << "note: HOME released at +" << report_->forward_release_ms
         << " ms (< " << kShallowStartReleaseMs << " ms): the carriage started close to\n"
            "the HOME edge. The reverse will probably meet the edge during its\n"
            "deceleration and end by its count at the start position: no sensor\n"
            "stop. The reverse is still required to return.\n"
         << std::flush;
}

void LockPosition::wait_reverse()
{
    const auto start = clock_.now_ms();
    bool motion = false, alerted = false, overdue_alerted = false;
    int first_home = -1;
    last_logged_ = 0xff00;
    for (unsigned poll = 0; poll < kLockMovePolls; ++poll) {
        const auto elapsed = elapsed_since(start);
        if (elapsed > kLockMoveDeadlineMs) break;
        const auto status = read_status();
        trace(true, elapsed, status, poll == 0);
        motion = motion || status.activity_reported();
        if (status.feed_finished() && report_->reverse_feed_finished_ms < 0)
            report_->reverse_feed_finished_ms = static_cast<int>(elapsed);
        if (status.home_reported() && first_home < 0) {
            first_home = static_cast<int>(elapsed);
            report_->reverse_home_ms = first_home;
        }

        if (first_home >= 0 && !status.home_reported())
            throw std::runtime_error("HOME released again during the reverse move");
        if (first_home < 0 && status.activity_reported() && elapsed > kReverseHomeMaxMs &&
            !overdue_alerted) {
            overdue_alerted = true;
            log_ << logging::as_error
                 << "ALERT: HOME not reported at the expected time while the motor is active. "
                    "The reverse is bounded to the forward travel (return to the start point). "
                    "On noise or a jam, CUT THE SCANNER POWER.\n"
                 << std::flush;
        }

        if (first_home >= 0 && status.activity_reported() &&
            elapsed - static_cast<unsigned>(first_home) > kStopLatencyMs) {
            report_->home_while_moving = true;
            if (!alerted) {
                alerted = true;
                const bool shallow_candidate =
                    allow_shallow_count_ && report_->shallow_start &&
                    report_->reverse_feed_finished_ms >= 0 &&
                    report_->reverse_feed_finished_ms < first_home;
                if (shallow_candidate) {
                    log_ << logging::as_info << "shallow return: observing bounded count end\n";
                } else {
                    log_ << logging::as_error
                         << "ALERT: HOME reached but the motor is still running: the sensor "
                            "stop did NOT occur. CUT THE SCANNER POWER NOW.\n" << std::flush;
                }
            }

            // Keep observing passively: no write, no STOP command.
        }

        if (motion && !status.activity_reported()) {
            report_->reverse_idle_ms = static_cast<int>(elapsed);
            report_->reverse_final_reg41 = status.r41;
            require(status.home_reported(),
                    "Reverse ended away from HOME: the sensor was never reported");

            // Same five conditions as before; the count end is named first
            // because it explains the other symptoms (late stop, HOME
            // while moving) when the edge lay in the deceleration.
            if (status.feed_finished()) {
                // Same acknowledged forward/reverse count, observed forward release
                // and reverse motion, HOME during deceleration, stable idle below.
                // This is evidence of a bounded return, not a measured absolute origin.
                if (allow_shallow_count_ && report_->shallow_start &&
                    report_->reverse_feed_finished_ms >= 0 &&
                    report_->reverse_feed_finished_ms < first_home &&
                    first_home >= static_cast<int>(kReverseHomeMinMs) &&
                    first_home <= static_cast<int>(kReverseHomeMaxMs)) {
                    report_->shallow_count_return = true;
                    return;
                }

                char text[200];
                std::snprintf(text, sizeof text,
                              "Reverse ended by its count, not on the sensor (FEEDFSH "
                              "from +%d ms, HOME +%d ms, idle +%u ms); with FEEDFSH "
                              "before HOME the edge lay in the deceleration; origin "
                              "not referenced",
                              report_->reverse_feed_finished_ms, first_home, elapsed);
                throw std::runtime_error(text);
            }

            require(!report_->home_while_moving,
                    "HOME was reached while the motor kept moving: stop by count, "
                    "origin not referenced");
            require(first_home >= static_cast<int>(kReverseHomeMinMs) &&
                    first_home <= static_cast<int>(kReverseHomeMaxMs),
                    "HOME reached outside the plausible reverse window");
            require(elapsed - static_cast<unsigned>(first_home) <= kStopLatencyMs,
                    "Motor stop came too late after HOME");
            return;
        }

        if (!motion && poll >= 10)
            throw std::runtime_error("Reverse move never reported motion");
        usb_.pause_ms(kLockPollMs);
    }

    throw std::runtime_error("Reverse move did not stop before its deadline");
}

void LockPosition::restore_e1()
{
    // Only after HOME with the motor idle; use the verified restoration sequence.
    write_checked(gl845::REG_0x02, 0x48);
    write_checked(gl845::REG_FEEDL, 0x00);
    write_checked(gl845::REG_FEEDL_MID, 0x00);
    write_checked(gl845::REG_FEEDL_LOW, 0x01);
    write_checked(gl845::REG_0x6A, 0x04);
    write_checked(gl845::REG_0x03, gl845::kLampOffControl);

    report_->lamp_off_at_ms = clock_.now_ms();
    const std::uint64_t lit = report_->lamp_off_at_ms >= lamp_on_at_ms_ ?
                              report_->lamp_off_at_ms - lamp_on_at_ms_ : 0;
    report_->lamp_lit_ms = static_cast<int>(std::min<std::uint64_t>(lit, kMaxReportedLampMs));

    steady_idle(true, -1);
    write(gl845::REG_0x0D, 0x04);                   // CLRMCNT; REG0D reads back 0
    reference_io::counters_zero(usb_);
}

void LockPosition::verify_restored()
{
    reference_io::expect_idle_e1_registers(usb_, e1core::HomeSensor::AT_HOME);
    steady_idle(true, report_->shallow_count_return ? -1 : 0);

    // A bounded shallow return may leave FEEDFSH set in otherwise idle E1.
    reference_io::ReadOnlyLink link(usb_);
    const auto snap = e1core::snapshot(link, reference_io::null_stream(), "post-LockPosition");
    const bool recognized = report_->shallow_count_return
        ? e1core::matches_e1_any_feed_flag(snap)
        : e1core::classify_snapshot(snap) == e1core::E1State::IDLE_E1;
    require(recognized, "Post-LockPosition state is not the recognized idle E1 state");
}

} // namespace opticbook4800
#endif
