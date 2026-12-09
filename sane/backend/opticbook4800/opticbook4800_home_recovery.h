// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/** @file @brief HOME recovery motor core, shared by SANE and maintenance.
 * Vendor recovery uses a 31200-step upper bound and a sensor stop (USB).
 * The bounded alternative is retained for maintenance tests.
 * No retry or emergency STOP; failures after power leave position uncertain.
 */
#ifndef BACKEND_OPTICBOOK4800_HOME_RECOVERY_H
#define BACKEND_OPTICBOOK4800_HOME_RECOVERY_H

#include "opticbook4800_exception_report.h"
#include "opticbook4800_log.h"
#include "opticbook4800_registers.h"
#include "opticbook4800_usb_protocol.h"
#include "opticbook4800_lock_position.h"
#include "opticbook4800_reference_io.h"
#include <cstdint>
#include <cstdio>
#include <ostream>
#include <stdexcept>
#include <string>
#include <vector>
namespace opticbook4800 {

namespace e1core {

/**
 * @brief E1 from the confirmed cold state with the carriage OFF HOME.
 *
 * HOME recovery only. The vendor applies its attach-time init
 * block, the E1 profile except REG02, with HOME=0 before recovery. The
 * same E1 writes as apply_profile(); the only difference is that HOME must
 * read 0 before and after. No motor power, no lamp, no movement.
 */
inline void apply_e1_off_home_from_cold(E1Link& link, std::ostream& out,
                                        bool* wrote_any = nullptr)
{
    if (wrote_any) *wrote_any = false;
    const auto before = snapshot(link, out, "HOME recovery: cold state inspection (raw registers)");
    require_idle(before, IdleBaseline::COLD, HomeSensor::OFF_HOME);
    if (!matches_observed_cold(before, HomeSensor::OFF_HOME))
        throw std::runtime_error("Not the observed cold state off HOME: power-cycle the "
                                 "scanner first; no write sent");
    out << logging::as_info
        << "HOME recovery: known cold state, carriage off HOME; applying E1 once.\n"
        << std::flush;
    if (wrote_any) *wrote_any = true;
    apply_profile(link, out, HomeSensor::OFF_HOME);
}

} // namespace e1core

// Derived (binary analysis + USB): vendor recovery programs -13 inches
// in quarter-steps (2400 per inch); deduct both ramps of 4*255 steps.
// The sensor, not this programmed count, terminates normal recovery.
constexpr std::uint32_t kWindowsEnsureHomeSteps = 31200;
constexpr std::uint32_t kHomeRecoveryFeedl = kWindowsEnsureHomeSteps - 8u * 0xffu;
constexpr unsigned kHomeRecoveryPollMs = 15;       ///< Windows ~15.5 ms.
constexpr unsigned kWindowsEnsureHomeWaitMs = 30000; ///< Vendor motor-stop wait, derived from binary analysis.

/** Read-only recovery eligibility; none of these states authorizes reconciliation. */
enum class HomeRecoveryInspection { HOME_IDLE, OFF_HOME_COLD, ACTIVE, UNKNOWN };

/** Classify the controller before any recovery journal record or hardware write.
 * HOME_IDLE is only a recognized register state, not a physical position proof.
 * A powered or active controller is refused even when HOME is asserted.
 * Unknown off-HOME states require a verified power cycle, not a blind reset.
 */
inline HomeRecoveryInspection inspect_home_recovery(const e1core::Snapshot& snap)
{
    if (e1core::reports_scan_or_motor_activity(snap))
        return HomeRecoveryInspection::ACTIVE;

    if (snap.status().home_reported())
        return e1core::classify_snapshot(snap) != e1core::E1State::UNKNOWN ?
            HomeRecoveryInspection::HOME_IDLE : HomeRecoveryInspection::UNKNOWN;

    return e1core::matches_observed_cold(snap, e1core::HomeSensor::OFF_HOME) ?
        HomeRecoveryInspection::OFF_HOME_COLD : HomeRecoveryInspection::UNKNOWN;
}

enum class HomeRecoveryOutcome {
    REFUSED_PREPOWER,   ///< Read-only refusal or failure before motor power.
    HOMED,              ///< Sensor stop observed, E1 restored and verified.
    UNCERTAIN           ///< Anything after motor power that is not HOMED.
};

/** Stable diagnostic name of a recovery outcome. */
inline const char* home_recovery_outcome_name(HomeRecoveryOutcome outcome)
{
    switch (outcome) {
        case HomeRecoveryOutcome::HOMED: return "HOMED";
        case HomeRecoveryOutcome::UNCERTAIN: return "UNCERTAIN";
        case HomeRecoveryOutcome::REFUSED_PREPOWER: break;
    }

    return "REFUSED_PREPOWER";
}

struct HomeRecoveryReport {
    HomeRecoveryOutcome outcome = HomeRecoveryOutcome::REFUSED_PREPOWER;
    std::string stage = "not started";
    std::string reason;
    int home_ms = -1;
    int idle_ms = -1;
    int feed_finished_ms = -1;
    unsigned move_commands = 0;
    std::uint8_t final_reg41 = 0;
};

/**
 * @brief Sensor-terminated reverse after E1 was applied off HOME.
 *
 * One instance, one run(). Writes restricted to an allowlist; one REG0F;
 * uploads only the SLOW curve (slots 0-2, as LockPosition) and the HOME
 * curve (slots 3/4, as Windows).
 */
class HomeRecovery {
public:
    HomeRecovery(ScanUsbTransactions& usb, ScanMotionJournal& journal,
                 LockPositionClock& clock, std::ostream& log)
        : usb_(usb), journal_(journal), clock_(clock), log_(log) {}
    HomeRecovery(const HomeRecovery&) = delete;
    HomeRecovery& operator=(const HomeRecovery&) = delete;

    /** Never throws; the report tells what happened. */
    HomeRecoveryReport run()
    {
        HomeRecoveryReport report;
        if (used_) {
            report.reason = "HomeRecovery instance already used";
            return report;
        }

        used_ = true;
        report_ = &report;
        try {
            check_constants();

            stage("preflight off HOME");
            preflight();                         // reads only

            stage("motor power");
            record(SessionEvent::RECOVERY_POWER);            // transition BEFORE MTRPWR
            powered_ = true;
            write_checked(gl845::REG_0x02, 0x1c);           // Windows: MTRPWR|FASTFED|MTRREV
            steady_idle(false, -1);

            stage("reverse preparation");
            write_checked(gl845::REG_0x6A, 0xff);
            write_checked(gl845::REG_FEEDL, static_cast<std::uint8_t>(feedl() >> 16));
            write_checked(gl845::REG_FEEDL_MID, static_cast<std::uint8_t>(feedl() >> 8));
            write_checked(gl845::REG_FEEDL_LOW, static_cast<std::uint8_t>(feedl()));
            load_tables();
            steady_idle(false, -1);

            stage("reverse movement");
            record(SessionEvent::RECOVERY_REV_SENT);         // transition BEFORE REG0F
            move();
            wait_home();
            steady_idle(true, 0);
            record(SessionEvent::RECOVERY_REV_HOME);

            stage("E1 restoration at HOME");
            restore_e1();

            stage("post-recovery verification");
            verify_restored();
            report.outcome = HomeRecoveryOutcome::HOMED;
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

private:
    using Status = gl845::ControllerStatus;

    static void require(bool ok, const std::string& why) { reference_io::require(ok, why); }

    /** Any failure after motor power leaves the position uncertain. */
    HomeRecoveryOutcome failure_outcome() const noexcept
    {
        return powered_ ? HomeRecoveryOutcome::UNCERTAIN : HomeRecoveryOutcome::REFUSED_PREPOWER;
    }

    std::uint32_t feedl() const { return kHomeRecoveryFeedl; }
    unsigned deadline_ms() const { return kWindowsEnsureHomeWaitMs; }

    void check_constants() const
    {
        // S = FEEDL + 2 x 4 x REG6A. Keep the Windows-reference count.
        require(kHomeRecoveryFeedl == 29160 &&
                motor_curve(MotorCurveKind::HOME)[0] == 27173 &&
                motor_curve(MotorCurveKind::HOME)[1023] == 183,
                "HOME recovery constants changed");
    }

    void stage(const char* name) { report_->stage = name; }

    void record(SessionEvent event)
    {
        // ScanMotionJournal::record() is noexcept: a failure is its false result.
        const bool ok = journal_.record(event);
        require(ok, std::string("Journal write failed before ") + event_name(event) +
                    "; nothing further sent");
    }

    /** Allowlisted pair write followed by the 0x20 acknowledgement. */
    void write(std::uint8_t address, std::uint8_t value)
    {
        const bool motor = address == gl845::REG_0x02 && (value == 0x1c || value == 0x48);
        const bool fast = address == gl845::REG_0x6A && (value == 0xff || value == 0x04);
        const bool feed =
            (address == gl845::REG_FEEDL && value == 0x00) ||
            (address == gl845::REG_FEEDL_MID && (value == ((feedl() >> 8) & 0xff) || value == 0x00)) ||
            (address == gl845::REG_FEEDL_LOW && (value == (feedl() & 0xff) || value == 0x01));
        const bool move = address == gl845::REG_0x0F && value == 0x01;
        const bool clear = address == gl845::REG_0x0D && value == 0x04;
        require(motor || fast || feed || move || clear,
                "Register write outside the HOME recovery allowlist");
        if (move) {
            require(moves_ < 1, "Second REG0F refused");
            ++moves_;                            // counted when attempted
        }

        reference_io::write_acknowledged_pair(usb_, address, value);
    }

    void write_checked(std::uint8_t address, std::uint8_t value)
    {
        write(address, value);
        reference_io::expect_register(usb_, address, value);
    }

    void move() { write(gl845::REG_0x0F, 0x01); }

    void load_tables()
    {
        // Windows loads only slots 3/4 (HOME curve) here; slots 0-2 get the
        // SLOW curve, as in the physically exercised LockPosition.
        reference_io::load_motor_tables(usb_, MotorCurveKind::HOME,
                                        "AHB address/size outside the HOME recovery allowlist");
    }

    Status read_status()
    {
        return reference_io::read_status(usb_);
    }

    /** Three reads 100 ms apart; feed_finished: 0 / 1 required, -1 either. */
    void steady_idle(bool home, int feed_finished)
    {
        // Software policy: retain the recovery executor's paced idle checks.
        constexpr int kRecoveryIdleSamples = 3;
        reference_io::steady_idle(usb_, home, feed_finished, kRecoveryIdleSamples);
    }

    void preflight()
    {
        // Windows reads HOME and MOTMFLG twice before its reverse; here the
        // complete E1 read-back, AFE check, counters and three idle samples
        // with HOME=0.
        reference_io::expect_idle_e1_registers(usb_, e1core::HomeSensor::OFF_HOME);
        steady_idle(false, -1);
    }

    unsigned elapsed_since(std::uint64_t start)
    {
        const auto now = clock_.now_ms();
        require(now >= start, "Monotonic clock moved backwards");
        return static_cast<unsigned>(now - start);
    }

    void trace(unsigned elapsed, const Status& status, bool force)
    {
        if (force || status.r41 != last_logged_) {
            char text[96];
            std::snprintf(text, sizeof text, "reverse +%u ms REG40=0x%02X REG41=0x%02X\n",
                          elapsed, static_cast<unsigned>(status.r40),
                          static_cast<unsigned>(status.r41));
            log_ << text << std::flush;
            last_logged_ = status.r41;
        }
    }

    void wait_home()
    {
        const auto start = clock_.now_ms();
        bool motion = false, alerted = false;
        int first_home = -1;
        last_logged_ = 0xff00;

        // The Windows reference has no position-dependent arrival window.
        // The observation deadline is not a physical stop command.
        for (unsigned poll = 0; poll <= deadline_ms() / kHomeRecoveryPollMs; ++poll) {
            const auto elapsed = elapsed_since(start);
            if (elapsed > deadline_ms()) break;
            const auto status = read_status();      // a failed read: UNCERTAIN, no retry
            trace(elapsed, status, poll == 0);
            motion = motion || status.activity_reported();
            if (status.feed_finished() && report_->feed_finished_ms < 0)
                report_->feed_finished_ms = static_cast<int>(elapsed);
            if (status.home_reported() && first_home < 0) {
                first_home = static_cast<int>(elapsed);
                report_->home_ms = first_home;
            }

            if (first_home >= 0 && !status.home_reported())
                throw std::runtime_error("HOME released again during the recovery reverse");
            if (first_home >= 0 && status.activity_reported() &&
                elapsed - static_cast<unsigned>(first_home) > kStopLatencyMs && !alerted) {
                alerted = true;
                log_ << logging::as_error
                     << "ALERT: HOME reached but the motor is still running: the sensor "
                        "stop did NOT occur. CUT THE SCANNER POWER NOW.\n"
                     << std::flush;
            }

            if (motion && !status.activity_reported()) {
                report_->idle_ms = static_cast<int>(elapsed);
                report_->final_reg41 = status.r41;
                require(status.home_reported(), "Recovery reverse ended away from HOME (count end: "
                                       "HOME not met within " + std::to_string(kWindowsEnsureHomeSteps) + " steps)");
                require(!status.feed_finished(),
                        "Recovery reverse ended by its count, not on the sensor");
                require(elapsed - static_cast<unsigned>(first_home) <= kStopLatencyMs,
                        "Motor stop came too late after HOME");
                return;
            }

            if (!motion && poll >= 10)
                throw std::runtime_error("Recovery reverse never reported motion");
            usb_.pause_ms(kHomeRecoveryPollMs);
        }

        throw std::runtime_error("Recovery reverse did not stop before its deadline");
    }

    void restore_e1()
    {
        // Same values and order as the LockPosition restoration; the lamp
        // was never switched on here.
        write_checked(gl845::REG_0x02, 0x48);
        write_checked(gl845::REG_FEEDL, 0x00);
        write_checked(gl845::REG_FEEDL_MID, 0x00);
        write_checked(gl845::REG_FEEDL_LOW, 0x01);
        write_checked(gl845::REG_0x6A, 0x04);
        steady_idle(true, -1);
        write(gl845::REG_0x0D, 0x04);                       // CLRMCNT; REG0D reads back 0
        reference_io::counters_zero(usb_);
    }

    void verify_restored()
    {
        reference_io::expect_idle_e1_registers(usb_, e1core::HomeSensor::AT_HOME);
        steady_idle(true, 0);

        reference_io::ReadOnlyLink link(usb_);
        const auto snap = e1core::snapshot(link, reference_io::null_stream(), "post-recovery");
        require(e1core::classify_snapshot(snap) == e1core::E1State::IDLE_E1,
                "Post-recovery state is not the recognized idle E1 state");
    }

    ScanUsbTransactions& usb_;
    ScanMotionJournal& journal_;
    LockPositionClock& clock_;
    std::ostream& log_;
    HomeRecoveryReport* report_ = nullptr;
    bool powered_ = false;
    unsigned moves_ = 0;
    unsigned last_logged_ = 0xff00;
    bool used_ = false;
};

} // namespace opticbook4800
#endif
