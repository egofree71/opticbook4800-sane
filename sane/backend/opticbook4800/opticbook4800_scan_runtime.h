// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/**
 * @file
 * @brief Private scan runtime shared by SANE and supervised maintenance.
 *
 * Declarations of the separately compiled acquisition runtime. Transport,
 * journal, diagnostics and host image processing belong to their own modules.
 * The E1 link and preparation need only the motorized-scan gate (offline
 * transport/E1 harnesses); the acquisition API needs the complete standard
 * gate set (OPTICBOOK4800_STANDARD_RUNTIME, opticbook4800_build_gates.h).
 */
#ifndef BACKEND_OPTICBOOK4800_SCAN_RUNTIME_H
#define BACKEND_OPTICBOOK4800_SCAN_RUNTIME_H

#include <atomic>
#include <iostream>
#include <string>

#include "opticbook4800_build_gates.h"
#include "opticbook4800_usb_protocol.h"

#if defined(OPTICBOOK4800_SCAN300_ANY_USB)
#include "opticbook4800.h"
#include "opticbook4800_scan_journal.h"
#include "opticbook4800_usb_transport.h"
#include "opticbook4800_scan_diagnostics.h"
#include "opticbook4800_image_modes.h"
#include "opticbook4800_afe_feedback.h"
#include "opticbook4800_calibration.h"
#include "opticbook4800_calibration_control.h"
#include "opticbook4800_calibration_usb.h"
#include "opticbook4800_acquisition.h"
#include "opticbook4800_scan_owner.h"
#include "opticbook4800_scan_usb_port.h"
#include "opticbook4800_e1_core.h"
#include "opticbook4800_usb_pacing.h"
#if defined(OPTICBOOK4800_STANDARD_RUNTIME)
#include "opticbook4800_lock_position.h"
#endif
#include <libusb-1.0/libusb.h>
#include <algorithm>
#include <chrono>
#include <cerrno>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <initializer_list>
#include <stdexcept>
#include <sstream>
#include <sys/file.h>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace opticbook4800 {

/** @brief Throws std::runtime_error with message if the required condition is false. */
inline void ensure(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

/** The shared E1 core over the same exclusive transport. */
class TransactionsE1Link final : public e1core::E1Link {
public:
    /** Borrows the already exclusive transport; it must outlive the adapter. */
    explicit TransactionsE1Link(ScanUsbTransactions& usb) : usb_(usb) {}
    /** Routes a control transfer by its USB direction bit, preserving the result count/error. */
    int control(std::uint8_t type, std::uint8_t request, std::uint16_t value,
                std::uint16_t index, unsigned char* data, std::uint16_t length,
                unsigned timeout_ms) override
    {
        return is_control_in(type) ?
            usb_.control_in(type, request, value, index, data, length, timeout_ms) :
            usb_.control_out(type, request, value, index, data, length, timeout_ms);
    }

    /** Delegates a delay in milliseconds to the borrowed transport. */
    void pause_ms(unsigned duration_ms) override { usb_.pause_ms(duration_ms); }
private:
    ScanUsbTransactions& usb_;
};

enum class Prepared { READY, TERMINAL };

/**
 * @brief Autonomous E1 preparation after live admission.
 *
 * Cold -> E1 + SDRAM once, journaled first (E1_APPLY). Idle E1 -> kept
 * (E1_KEPT). A recognized rested session -> warm E1 reapplication
 * (E1_REAPPLY). Anything else -> clean refusal (ABORTED_PREPOWER), no write.
 * A failure after writes records E1_FAILED. A failed first read-only
 * snapshot leaves the previous session state unchanged.
 * @param journal Locked in-memory session.
 * @param usb Exclusive device transport.
 * @param require_idle_e1_kept Refuse any state other than recognized idle E1.
 */
Prepared prepare_e1(ScanJournal& journal, ScanUsbTransactions& usb,
                    bool require_idle_e1_kept = false);

/** @brief Identifies the source revision in every run's output. */
constexpr const char* kScanRevision = "opticbook4800-scan 2026-12-14 afe-limits";

#if defined(OPTICBOOK4800_STANDARD_RUNTIME)
/** Production monotonic clock shared by referencing and lamp timing. */
class SteadyLockClock final : public LockPositionClock {
public:
    /** Returns steady-clock milliseconds; the epoch is unspecified. */
    std::uint64_t now_ms() override
    {
        return static_cast<std::uint64_t>(
            std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count());
    }
};

/**
 * @brief Gated LockPosition after a successful prepare_e1().
 * On TERMINAL the session records ABORTED_PREPOWER, LOCK_ABORTED or UNCERTAIN.
 * @param journal Locked session history.
 * @param usb Exclusive transport.
 * @param clock Monotonic clock in milliseconds.
 * @param result Optional output for the referencing report.
 */
Prepared run_lock_position(ScanJournal& journal, ScanUsbTransactions& usb,
                           LockPositionClock& clock, LockPositionReport* result = nullptr);

/** Keeps the frame in memory so disk latency never delays a bulk read. */
struct MemoryOutput final : RawImageOutput {
    std::vector<std::uint8_t> bytes; ///< Owned raw storage; the host may compact received rows in place.
    /**
     * @brief Preallocates the exact raw frame budget before acquisition.
     * @param count Nonzero raw byte count.
     * @pre bytes is empty; allocation may throw. Without this call the
     * output appends without a budget (offline fixtures only).
     */
    void prepare_exact(std::size_t count);
    /** @return True only when the preallocated byte budget has been filled exactly. */
    bool exact_complete() const noexcept;
    /** @brief Published raw prefix, synchronized with the single writer; exact mode only. */
    std::size_t written() const noexcept { return exact_written_.load(std::memory_order_acquire); }
    /** @brief Accepts raw bytes into the owned buffer; a budget overrun is refused in exact mode. */
    bool write(const std::uint8_t* data, std::size_t size) override;
private:
    std::size_t exact_budget_ = 0;
    std::atomic<std::size_t> exact_written_{0};
};

/** @brief Clock for standard mechanical referencing. No alternate origin policy. */
struct ScanReferencing {
    LockPositionClock* clock;   ///< Borrowed clock; must outlive the run.
    explicit ScanReferencing(LockPositionClock* source) : clock(source) {}
};

/** Standard origin policy; a kept origin always requires fresh E1 evidence. */
enum class ReferencingDecision {
    RUN_LOCK_POSITION,
    KEEP_ORIGIN_IF_IDLE_E1
};

/**
 * @brief Selects normal LockPosition or retention of a same-process origin.
 * A prior verified LockPosition stop can be kept only after LOCK_RESTED
 * or ABORTED_PREPOWER and successful fresh idle-E1 verification.
 */
ReferencingDecision referencing_decision(const ScanJournal& journal);

/**
 * @brief Credits this run's LockPosition lamp time to the session port.
 *
 * Only after a successful LockPosition that wrote its lamp-off (E1
 * restoration). The port measures the dark interval at its own relight and
 * applies its lit-again policy; see BoundedScanUsbPort::credit_lamp_warmup().
 */
void credit_lock_lamp_time(BoundedScanUsbPort& port, const LockPositionReport& lock,
                           LockPositionClock& clock);

/**
 * @brief Executes one capture-backed motorized acquisition without file output.
 *
 * Real hardware runs the full-area profiles selected by the SANE backend
 * (100..1200 dpi) and the stationary fixture's profile.
 *
 * Session checks, initial read-only snapshot, BEGIN_SCAN, E1 preparation,
 * standard referencing, then the bounded port and scan pipeline. On
 * success the port has recorded SCAN_RESTED and `output` holds the complete
 * raw frame. Failure records the appropriate in-memory terminal state.
 * An initial snapshot failure leaves previous provenance unchanged.
 * Shared by the SANE backend and the separate stationary fixture.
 *
 * @param journal Live session and held interprocess lock.
 * @param usb Exclusive device transport for the same session.
 * @param output Raw frame sink; the host may process its synchronized prefix.
 *        No successful complete image may be reported on transfer failure.
 * @param plan Already validated acquisition plan, unchanged throughout this call.
 * @param referencing Requested origin/referencing policy.
 * @param early_cancel Optional atomic request; not an emergency motor stop.
 * @param stationary_boundary Fixture-only observer; null in the SANE backend.
 * @param cached Matching, still-valid host calibration selected by the
 * session owner, or null for a full calibration.
 * @param completed Receives freshly calibrated data only on normal completion
 *        with reusable shading and no offset limit or minimum-gain saturation.
 * @param observer Optional host-only completion notification after the complete image
 * and checked SCAN clear, before passive HOME confirmation.
 * @return 0 for a complete raw frame, 2 for clean cancellation, 1 for a reported failure.
 * @throws std::runtime_error On a refused admission or invalid precondition.
 */
int acquire_scan(ScanJournal& journal, ScanUsbTransactions& usb,
                 MemoryOutput& output, const ScanPlan& plan, ScanReferencing referencing,
                 const std::atomic<bool>* early_cancel = nullptr,
                 StationaryBoundaryObserver stationary_boundary = nullptr,
                 const CalibrationResult* cached = nullptr,
                 CalibrationResult* completed = nullptr,
                 const ImageCompleteObserver& observer = {});

#if defined(OPTICBOOK4800_ENABLE_HOME_RECOVERY_USB)
/** @brief Recover a cold off-HOME controller once, verifying the sensor stop and E1.
 * @pre Exclusive transport and material-first session; no history is read.
 * @return 0 after verified HOME, 1 on failure; no automatic retry.
 */
int recover_home(ScanJournal& journal, ScanUsbTransactions& usb, LockPositionClock& clock);
#endif

#endif // OPTICBOOK4800_STANDARD_RUNTIME

} // namespace opticbook4800
#endif // OPTICBOOK4800_SCAN300_ANY_USB

#endif // BACKEND_OPTICBOOK4800_SCAN_RUNTIME_H
