// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_LOCK_POSITION_H
#define BACKEND_OPTICBOOK4800_LOCK_POSITION_H

/**
 * @file
 * @brief Bounded mechanical referencing at the HOME sensor (LockPosition).
 *
 * A forward release followed by a reverse sensor stop establishes the
 * scan origin. Both moves and subsequent scans were exercised on Linux
 * hardware. The automatic-return parking position can be about 28 image
 * lines behind the reference, producing a gray band if used directly.
 *
 * Observed (USB, vendor RGB 300 dpi): forward 2400 quarter-steps,
 * reverse upper bound 16800; reverse stops on HOME with FEEDFSH=0.
 * Observed (Linux hardware): a reverse limited to 2400 with the long
 * ramp crossed HOME during deceleration and ended by count (FEEDFSH=1).
 * See SAFETY.md and VALIDATION.md for the scope of the comparative evidence.
 *
 * Derived (motor model and Linux referencing observations): the ASIC
 * did not stop on the HOME edge when it fell in count deceleration; it did
 * stop on the edge in successful constant-speed returns. Whether this is a
 * universal controller rule remains unverified. With REG6A=0xFF the
 * acceleration and deceleration each take 4 x 255 = 1020 quarter-steps.
 *
 * Travel bound: both moves are programmed for 2400 quarter-steps, so
 * a count end returns to the starting rest position if no steps are lost.
 * This was observed on Linux; no clearance behind HOME is assumed.
 *
 * With REG6A=0xFF and S=2400 the deceleration (last 1020 steps) would
 * contain the HOME edge, which lies only d ~ 250-350 steps in front of the
 * rest position (derived from Linux timing: 247-390 after an AGOHOME park;
 * see SAFETY.md). No sensor stop was observed in that case. Use the short
 * ramp REG6A=0x31 (4 x 49 = 196 steps, the value of the physically executed
 * full-area final feed), FEEDL=2008 (0x0007D8): 196 + 2008 + 196 = 2400.
 * The constant-speed span is [196, 2204] steps; the edge at 2400-d lies in
 * it when d > 196 (about 50-150 steps of margin). Peak period is LOCK curve
 * entry 195 (779 ticks, ~0.31 ms/step): a slower approach than Windows.
 * If d <= 196 (e.g. a previous sensor stop), a count return at the original
 * position is expected (observed on Linux hardware). The runtime admits
 * only the explicitly checked shallow-return signature in this case.
 * Residual risk: steps lost during the forward would make the full reverse
 * count end behind the start by the number of lost steps.
 *
 * Phase power: Windows (USB, RGB 300 dpi) starts the forward move 7 ms
 * after REG02=0x18. Linux retains the two groups of three HOME/idle samples
 * 100 ms apart surrounding feed/table preparation (~0.4 s).
 *
 * Linux sequence (physically exercised): preload SLOW in slots 0-2,
 * acknowledge and read back register writes, and reuse LOCK in slots 3/4
 * for reverse. Omit vendor post-move A6 and 60-65 writes; verify
 * 61/62/64/65 = 0 instead. REG0D=0x04 (CLRMCNT) clears FEDCNT before
 * the first scan motion, as required by the scan path.
 *
 * Software policy:
 *  - movement only from an idle E1 state at HOME with zero counters;
 *  - every REG0F and phase power follow a successful session transition;
 *  - no software STOP, no retry, no second REG0F after any failure;
 *  - the normal reverse result requires sensor-stop evidence:
 *    HOME and motor idle within kStopLatencyMs of the first HOME sample,
 *    FEEDFSH still 0, first HOME within a plausible window;
 *    material-first sessions may also accept the bounded shallow count
 *    return after its separate signature and E1 restoration checks;
 *  - anything else is UNCERTAIN: the carriage may be off the origin and no
 *    automatic resumption or reconciliation is possible.
 */

#include "opticbook4800_log.h"
#include "opticbook4800_registers.h"
#include "opticbook4800_e1_core.h"
#include "opticbook4800_motor_tables.h"
#include "opticbook4800_scan_usb_port.h"

#include <cstdint>
#include <cstdio>
#include <ostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace opticbook4800 {

/** Windows LockPosition forward distance (one inch; vendor configuration). */
constexpr std::uint32_t kLockForwardQuarterSteps = 2400;
/** Windows reverse upper bound; reference only, never sent by Linux. */
constexpr std::uint32_t kWindowsLockReverseQuarterSteps = 16800;
/** Linux reverse: same programmed length as the forward (intrinsic bound). */
constexpr std::uint32_t kLockReverseQuarterSteps = kLockForwardQuarterSteps;
// Software policy (bounded Linux reverse): 49 groups of 4 quarter-steps.
// FEEDL + 2*4*49 = 2400 quarter-steps, the same span as the forward move.
// Keep FEEDL independently checked by check_constants().
constexpr std::uint8_t kLockReverseRamp = 0x31;
constexpr std::uint32_t kLockReverseFeedl = 2008;

constexpr unsigned kLockPollMs = 15;          ///< Windows polls about every 15 ms.
// Software policy: per-move bounds (poll count and elapsed ms, respectively);
// the modeled reverse lasts ~0.85 s by count, not a hardware timeout.
constexpr unsigned kLockMovePolls = 160;
constexpr unsigned kLockMoveDeadlineMs = 2000;
/// Observed (Linux hardware): release took 45 ms from deeper AGOHOME parking.
/// Referencing may start just behind the edge after a sensor stop; one poll
/// is the minimum (vendor sensor stop within one 15-ms poll).
constexpr unsigned kForwardReleaseMinMs = 15;
// Software policy: bounded release window (SAFETY.md).
constexpr unsigned kForwardReleaseMaxMs = 405;
/// Slower reverse (short ramp): HOME expected near 0.65-0.75 s; the count
/// itself would end near 0.85 s.
constexpr unsigned kReverseHomeMinMs = 400;
constexpr unsigned kReverseHomeMaxMs = 1200;
constexpr unsigned kStopLatencyMs = 45;         ///< <= 3 polls; Windows <= 15 ms.
/// Shallow-return threshold: earlier release suggests a start within about
/// 196 steps of the edge (LOCK curve, REG6A=0xFF). The model predicts release
/// at 36/62/115/156 ms for 20/60/196/350 steps, plus up to one poll. Linux
/// observed 155 ms before a sensor stop and 63 ms before a count return.
/// A shallow reverse may meet the edge during deceleration (SAFETY.md).
constexpr unsigned kShallowStartReleaseMs = 125;

/**
 * @brief Monotonic time source; real steady clock or the simulator's.
 *
 * The same type as the bounded port's clock, so that one clock times both
 * LockPosition and the lamp lead of the scan session that follows it.
 */
using LockPositionClock = ScanClock;

/** Terminal classification of a single referencing attempt. */
enum class LockPositionOutcome {
    HOMED,             ///< Referencing accepted (sensor or checked shallow count); E1 restored.
    REFUSED_PREPOWER,  ///< Read-only refusal: nothing was written.
    ABORTED_LAMP,      ///< Lamp written, phases never powered: blocking.
    UNCERTAIN          ///< Phases may have been powered: blocking.
};

/** @brief One observed status pair during the bounded forward or reverse feed. */
struct LockStatusSample {
    bool reverse; ///< True for the reverse feed.
    unsigned elapsed_ms; ///< Milliseconds since this movement began.
    std::uint8_t reg40; ///< Observed REG40 status byte.
    std::uint8_t reg41; ///< Observed REG41 status byte.
};

/** Recorded observations and terminal result of one referencing attempt. */
struct LockPositionReport {
    LockPositionOutcome outcome = LockPositionOutcome::REFUSED_PREPOWER;
    std::string stage = "preflight"; ///< Last entered procedure stage.
    std::string reason; ///< Failure diagnostic; empty on successful completion.
    unsigned move_commands = 0; ///< Attempted REG0F commands, including ambiguous writes.
    int forward_release_ms = -1; ///< Milliseconds to HOME release; -1 if not observed.
    int forward_idle_ms = -1; ///< Milliseconds to forward idle; -1 if not observed.
    int reverse_home_ms = -1; ///< Milliseconds to reverse HOME assertion; -1 if not observed.
    int reverse_idle_ms = -1; ///< Milliseconds to reverse idle; -1 if not observed.
    int reverse_feed_finished_ms = -1;  ///< Milliseconds to first reverse FEEDFSH; -1 if not observed.
    bool shallow_count_return = false; ///< Bounded count return accepted.
    bool shallow_start = false;       ///< Forward release before kShallowStartReleaseMs.
    bool home_while_moving = false;   ///< Sensor stop not observed in time.
    std::uint8_t reverse_final_reg41 = 0; ///< Last sampled idle REG41 after observed reverse motion.
    /// Clock time from the lamp-on write (REG03=0x10) to the E1 restoration's
    /// lamp-off write (REG03=0x00); -1 until that lamp-off has been written.
    int lamp_lit_ms = -1; ///< Earlier lamp-on duration in ms; -1 if unavailable.
    std::uint64_t lamp_off_at_ms = 0;  ///< Clock time of that lamp-off write.
    std::vector<LockStatusSample> trace; ///< At most 512 movement status samples.
};

/** Stable diagnostic name; unknown values are reported as UNCERTAIN. */
inline const char* lock_outcome_name(LockPositionOutcome outcome)
{
    switch (outcome) {
    case LockPositionOutcome::HOMED: return "HOMED";
    case LockPositionOutcome::REFUSED_PREPOWER: return "REFUSED_PREPOWER";
    case LockPositionOutcome::ABORTED_LAMP: return "ABORTED_LAMP";
    case LockPositionOutcome::UNCERTAIN: return "UNCERTAIN";
    }

    return "UNCERTAIN";
}

/** Whether LockPosition accepts the bounded shallow HOME return signature. */
enum class ShallowReturn { REFUSED, ACCEPTED };

/**
 * @brief Executes LockPosition once on an injected transport.
 *
 * One instance, one run(). The register writes are restricted to an
 * allowlist; at most two REG0F; uploads only the LOCK/SLOW curves.
 */
class LockPosition {
public:
    /**
     * @brief Binds the referencing procedure to a single exclusive device session.
     * @param usb Borrowed transport.
     * @param journal In-memory motor-event recording capability.
     * @param clock Monotonic clock in milliseconds.
     * @param log Diagnostic stream.
     * @param shallow Whether the observed shallow return signature is accepted
     *        (material-first sessions).
     * @pre All dependencies outlive the referencing procedure.
     */
    LockPosition(ScanUsbTransactions& usb, ScanMotionJournal& journal,
                 LockPositionClock& clock, std::ostream& log,
                 ShallowReturn shallow = ShallowReturn::REFUSED)
        : usb_(usb), journal_(journal), clock_(clock), log_(log),
          allow_shallow_count_(shallow == ShallowReturn::ACCEPTED) {}
    LockPosition(const LockPosition&) = delete;
    LockPosition& operator=(const LockPosition&) = delete;

    /**
     * @brief Executes the bounded referencing procedure once and reports its terminal outcome.
     * @pre Caller has established the admissible starting origin and journal policy.
     * @return HOMED after sensor-stop checks and verified E1 restoration, or an
     * explicitly accepted bounded shallow count return.
     * Procedure failures are reported as refusal, lamp-only abort or uncertain motor state;
     * no automatic retry. Unexpected allocation or reporting exceptions may propagate.
     */
    LockPositionReport run();

private:
    /** Furthest potentially side-effecting phase; determines failure classification. */
    enum class Phase { READ_ONLY, WRITES, POWERED };

    using Status = gl845::ControllerStatus;

    /** Outcome of a failure at the current phase: refusal, lamp-only abort or uncertain. */
    LockPositionOutcome failure_outcome() const noexcept;

    /** Rejects inconsistent feed/ramp constants before any device access. */
    static void check_constants();

    /** Updates the current run's report label; requires an active report. */
    void stage(const char* name) { report_->stage = name; }

    /** Records event before the associated operation; throws on refusal. */
    void record(SessionEvent event);

    /**
     * @brief Sends an allowlisted register pair and verifies the USB acknowledgement.
     * Counts attempted motion triggers, even on ambiguous failure; at most two.
     * @throws std::runtime_error On refusal, short transfer or invalid acknowledgement.
     */
    void write(std::uint8_t address, std::uint8_t value);

    /** Performs the allowlisted acknowledged write, then verifies its register readback. */
    void write_checked(std::uint8_t address, std::uint8_t value);

    /** Issues one bounded feed trigger after the caller has persisted its motion event. */
    void move() { write(gl845::REG_0x0F, 0x01); }

    /** Reads REG40/41 and rejects an unexpected controller status signature. */
    Status read_status();

    /**
     * @brief Requires a fresh idle sample with the requested reported HOME state.
     * @param home Required HOME flag.
     * @param feed_finished Required FEEDFSH: 0 or 1; -1 ignores the flag.
     * @param after_move Require three samples 100 ms apart after completed motion.
     * Throws on a refused sample or read.
     */
    void steady_idle(bool home, int feed_finished, bool after_move = false);

    /**
     * Read-only check of E1, AFE, table routing, counters and HOME/idle before any write.
     */
    void preflight();

    /**
     * Verifies the split of the requested quarter-step distance against the supplied FEEDL
     * bytes, then programs and reads back the feed/ramp.
     */
    void set_feed(std::uint32_t quarter_steps, std::uint8_t r3d, std::uint8_t r3e,
                  std::uint8_t r3f);

    /** Programs and verifies the reviewed equal-distance reverse with the shorter ramp. */
    void set_reverse_feed();

    /** Uploads the fixed SLOW and LOCK curves to their five prescribed slots. */
    void load_tables();

    /** Returns elapsed monotonic milliseconds; throws if the clock goes backwards. */
    unsigned elapsed_since(std::uint64_t start);

    /**
     * Stores up to 512 status samples; logs on REG41 changes or when force is true. No USB
     * access.
     */
    void trace(bool reverse, unsigned elapsed, const Status& status, bool force);

    /**
     * Polls passively for observed movement, timely HOME release, feed completion and stable
     * off-HOME idle; throws on refusal or deadline.
     */
    void wait_forward();

    /** Log only: what the forward release time implies for the reverse. */
    void note_start_depth();

    /**
     * Polls passively for the timed HOME sensor stop, rejecting count termination, late stop or
     * missing motion; never sends STOP or retries.
     */
    void wait_reverse();

    /**
     * After verified HOME/idle, restores the E1 motor/feed/lamp settings, records lamp timing
     * and clears/verifies counters.
     */
    void restore_e1();

    /**
     * Read-only verification of the restored E1/AFE state, zero counters and stable HOME/idle
     * with FEEDFSH clear.
     */
    void verify_restored();

    ScanUsbTransactions& usb_;
    ScanMotionJournal& journal_;
    LockPositionClock& clock_;
    std::ostream& log_;
    const bool allow_shallow_count_; ///< Enabled by material-first sessions only.
    LockPositionReport* report_ = nullptr; ///< Borrowed local report during run() only.
    std::uint64_t lamp_on_at_ms_ = 0;
    Phase phase_ = Phase::READ_ONLY;
    unsigned moves_ = 0; ///< Attempted REG0F writes in this instance.
    unsigned last_logged_ = 0xff00; ///< Previous logged REG41; sentinel forces the first log.
    bool used_ = false;
};

} // namespace opticbook4800
#endif
