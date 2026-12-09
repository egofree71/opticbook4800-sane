// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/**
 * @file
 * @brief Material-first admission, recovery, acquisition and calibration reuse.
 *
 * Shared by the hardware and simulation acquirers; derived classes supply
 * transport lifetime, attachment identity, clock and state directory, and
 * optional fixture/accounting hooks. Every USB request goes
 * through the runtime's exclusive transport; this file frames no transfer.
 */
#include "opticbook4800_material_acquirer.h"
#include "../backend/opticbook4800/opticbook4800_standby.h"

#include "../backend/opticbook4800/opticbook4800_environment.h"
#include "../backend/opticbook4800/opticbook4800_exception_report.h"
#include "../backend/opticbook4800/opticbook4800_home_recovery.h"

#include <atomic>
#include <chrono>
#include <exception>
#include <iostream>
#include <thread>

namespace opticbook4800 {

namespace {

/**
 * Presents a raw prefix on a separate host thread. The USB worker only
 * copies its existing blocks and releases the raw watermark; it never
 * waits for a reader, renderer or frontend during image reception.
 */
class ProgressiveFrame {
public:
    ProgressiveFrame(const ScanPlan& plan, std::shared_ptr<MemoryOutput> output,
                     const saneapi::Acquirer::FramePublisher& publish,
                     const std::atomic<bool>& cancel)
        : output_(std::move(output)), frame_(output_, &output_->bytes),
          presentation_(plan), rows_(plan.output_lines),
          extent_(plan.output_x0, plan.output_y0, plan.output_x0 + plan.output_width,
                  plan.output_y0 + plan.output_lines), publish_(publish), cancel_(cancel)
    {
        thread_ = std::thread(&ProgressiveFrame::run, this);
    }

    ~ProgressiveFrame() {
        stop_.store(true);
        if (thread_.joinable()) thread_.join();
    }

    /** Only called after verified raw completion and image finish. */
    SANE_Status finish() {
        if (!output_->exact_complete()) return SANE_STATUS_IO_ERROR;
        thread_.join();
        if (failure_) std::rethrow_exception(failure_);
        if (cancel_.load()) return SANE_STATUS_CANCELLED;
        if (status_ != SANE_STATUS_GOOD) return status_;
        return publish_(frame_, extent_, rows_, true);
    }

private:
    void run() noexcept {
        try {
            unsigned presented = 0;
            std::size_t consumed = 0;
            while (!stop_.load() && !cancel_.load()) {
                const auto ready = output_->written();
                if (ready != consumed) {
                    const auto rows = presentation_.advance(*frame_, ready);
                    consumed = ready;
                    if (rows != presented) {
                        status_ = publish_(frame_, extent_, rows, false);
                        if (status_ != SANE_STATUS_GOOD) return;
                        presented = rows;
                        if (rows == rows_) return;
                    }
                } else {
                    // No image data during preparation; poll less often until
                    // the first bytes arrive, then retain progressive cadence.
                    // Only the host watermark is polled, never the device.
                    std::this_thread::sleep_for(std::chrono::milliseconds(consumed == 0 ? 20 : 2));
                }
            }
        } catch (...) {
            failure_ = std::current_exception();
        }
    }

    std::shared_ptr<MemoryOutput> output_;
    std::shared_ptr<std::vector<std::uint8_t>> frame_;
    ScanPresentation presentation_;
    unsigned rows_; ///< Total output rows expected by the presentation plan.
    PixelRect extent_;
    const saneapi::Acquirer::FramePublisher& publish_; ///< Borrowed for this acquisition.
    const std::atomic<bool>& cancel_; ///< Borrowed worker cancellation flag.
    std::atomic<bool> stop_{false};
    SANE_Status status_ = SANE_STATUS_GOOD; ///< Read by finish() only after joining.
    std::exception_ptr failure_; ///< Captured on the presentation thread; read after joining.
    std::thread thread_;
};

const char* mode_name(ImageMode mode)
{
    switch (mode) {
    case ImageMode::COLOR: return "Color";
    case ImageMode::GRAY: return "Gray";
    case ImageMode::BLACK_WHITE: return "Black&White";
    }
    return "unknown";
}

const char* status_name(SANE_Status status)
{
    switch (status) {
    case SANE_STATUS_GOOD: return "GOOD";
    case SANE_STATUS_CANCELLED: return "CANCELLED";
    case SANE_STATUS_DEVICE_BUSY: return "DEVICE_BUSY";
    case SANE_STATUS_INVAL: return "INVAL";
    case SANE_STATUS_IO_ERROR: return "IO_ERROR";
    case SANE_STATUS_NO_MEM: return "NO_MEM";
    case SANE_STATUS_ACCESS_DENIED: return "ACCESS_DENIED";
    default: return "OTHER";
    }
}

/** Session state for a message: empty means no transition was recorded yet. */
std::string state_text(const ScanJournal& journal)
{
    const SessionEvent state = journal.last_state();
    return state == SessionEvent::NONE ? std::string("none recorded")
                                       : std::string("'") + event_name(state) + "'";
}

/**
 * Logs (ERROR) the exception being handled, which escaped the acquisition
 * body, with the last session event. Called from the handler while the
 * journal, and with it the persistent log, is still alive.
 */
void log_caught_exception(const ScanJournal* journal, const char* file, int line,
                              const char* function, const char* operation = "scan") noexcept
{
    diagnostics::ExceptionText text;
    text.capture_current(file, line, function);
    if (journal && journal->last_state() != SessionEvent::NONE)
        text.add_context("session", event_name(journal->last_state()));
    logging::log_text(logging::Level::Error, operation, text.c_str());
}

/**
 * Logs (ERROR) the exception being handled unless it is a std::runtime_error,
 * the project's channel for refusals whose message is the cause. For handlers
 * outside the worker thread, where the per-thread latch is not reported.
 */
void log_unless_refusal(const ScanJournal* journal, const char* file, int line,
                        const char* function, const char* operation = "scan") noexcept
{
    try {
        throw;
    } catch (const std::runtime_error&) {
    } catch (...) {
        log_caught_exception(journal, file, line, function, operation);
    }
}

/** What an operator needs after a failed acquisition, from the final session state. */
std::string failure_reason(const ScanJournal& journal)
{
    const SessionEvent state = journal.last_state();
    if (state == SessionEvent::UNCERTAIN)
        return "scanner state is UNCERTAIN: cut the power if anything still moves, then "
               "inspect the scanner at rest (see the ERROR lines above)";
    if (state == SessionEvent::ABORTED_PREPOWER)
        return "refused before the scan session powered the motor (see the ERROR lines above)";
    if (state == SessionEvent::NONE)
        return "refused before any session transition was recorded (see the ERROR lines above)";
    return "did not complete; session state " + state_text(journal) +
           " (see the ERROR lines above)";
}

} // namespace

MainStartMode hardware_mode(ImageMode mode)
{
    return mode == ImageMode::COLOR ? MainStartMode::RGB : MainStartMode::GRAY;
}

PlatenGeometry MaterialAcquirer::geometry(std::uint32_t dpi) const
{
    return full_platen_geometry(dpi);
}

SANE_Status MaterialAcquirer::prepare(std::string& reason)
{
    return prepare(reason, false);
}

SANE_Status MaterialAcquirer::prepare(std::string& reason, bool standby_operation)
{
    const char* operation = standby_operation ? "standby" : "scan";
    const auto severity = standby_operation ? logging::Level::Warning : logging::Level::Error;
    const auto log_refusal = [&] {
        logging::persist(severity, operation, std::string(operation) + " refused: " + reason);
    };
    completed_request_ = false;
    recovery_pending_ = false;
    request_start_ = std::chrono::steady_clock::now();
    // Software policy: allow a short host-side wait for a concurrent panel
    // poll to release the scanner lock (32-ms read), without retrying USB.
    constexpr unsigned kLockWaitMs = 200;
    constexpr unsigned kLockRetryMs = 20;
    const auto lock_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(kLockWaitMs);
    for (;;) {
        try {
            // Process-local provenance: shared by every handle of this process.
            static ScanJournal::SessionState session;
            journal_.reset(new ScanJournal(state_directory(), session, fresh_session(),
                                           private_fixture()));
            // The persistent log exists from here on: the process's first
            // request leaves the environment banner in it, once.
            if (journal_->log_available())
                environment::log_once(kScanRevision, usb_library_version());
            break;
        } catch (const ScannerLockBusy& error) {
            // A read-only panel poll holds the lock for one 32-ms read.
            // Allow a bounded host-side wait, never a hardware retry.
            if (std::chrono::steady_clock::now() < lock_deadline) {
                std::this_thread::sleep_for(std::chrono::milliseconds(kLockRetryMs));
                continue;
            }
            reason = error.what();
            calibration_ = CalibrationResult{};
            return SANE_STATUS_DEVICE_BUSY;
        } catch (const std::exception& error) {
            log_unless_refusal(nullptr, OPTICBOOK4800_SITE, operation);
            reason = std::string("scanner lock unavailable: ") + error.what();
            calibration_ = CalibrationResult{};
            return SANE_STATUS_ACCESS_DENIED;
        }
    }
    if (journal_->recovery_since_scan() && !journal_->clear_to_start()) {
        reason = "Recovery failed or incident repeated in this process; external inspection required";
        log_refusal();
        journal_.reset();
        calibration_ = CalibrationResult{};
        return SANE_STATUS_ACCESS_DENIED;
    }
    try {
        open_transport();
    } catch (const ScannerUsbAccessDenied& error) {
        reason = error.what();
        log_refusal();
        journal_.reset();
        calibration_ = CalibrationResult{};
        return SANE_STATUS_ACCESS_DENIED;
    } catch (const ScannerClaimFailed& error) {
        reason = error.what();
        if (standby_operation) log_refusal();
        journal_.reset();
        calibration_ = CalibrationResult{};
        return SANE_STATUS_DEVICE_BUSY;
    } catch (const std::exception& error) {
        log_unless_refusal(journal_.get(), OPTICBOOK4800_SITE, operation);
        reason = std::string("scanner unavailable: ") + error.what();
        log_refusal();
        journal_.reset();
        calibration_ = CalibrationResult{};
        return SANE_STATUS_IO_ERROR;
    }
    return SANE_STATUS_GOOD;
}

SANE_Status MaterialAcquirer::presence(unsigned& connection)
{
    const auto status = enumerated_connection(connection);
    if (status != SANE_STATUS_GOOD || connection == 0 || connection != calibrated_connection_)
        calibration_ = CalibrationResult{};
    return status;
}

SANE_Status MaterialAcquirer::standby(bool armed)
{
    std::string reason;
    const auto prepared = prepare(reason, true);
    if (prepared != SANE_STATUS_GOOD) {
        logging::log_text(logging::Level::Warning, "standby", reason.c_str());
        return prepared;
    }
    SANE_Status result = SANE_STATUS_IO_ERROR;
    bool e1_wrote = false;
    try {
        TransactionsE1Link link(transport());
        logging::LogStream detail(logging::Level::Debug, "standby");
        auto snap = e1core::snapshot(link, detail, "Standby live inspection");
        if (connection_id() != calibrated_connection_) calibration_ = CalibrationResult{};
        if (!journal_->clear_to_start())
            throw std::runtime_error("Standby refused: unresolved session state");
        if (e1core::classify_snapshot(snap) == e1core::E1State::COLD) {
            calibration_ = CalibrationResult{};
            if (armed) {
                // Cold HOME invalidates any retained mechanical origin before
                // the stationary E1 profile can make the controller look warm.
                note_cold_home();
                e1core::ensure_e1_ready(link, detail, &e1_wrote);
                snap = e1core::snapshot(link, detail, "Standby after E1");
                if (!standby::configured_idle(snap) || !e1core::counters_zero(link))
                    throw std::runtime_error("Standby E1 did not reach recognized zero-counter rest");
                logging::persist(logging::Level::Info, "standby",
                                 "Controller initialized without motion (E1) for standby");
            } else result = SANE_STATUS_GOOD;
        }
        if (result != SANE_STATUS_GOOD) {
            if (!standby::configured_idle(snap))
                throw std::runtime_error("Standby refused: controller not at recognized rest");
            const auto bits = snap.get(0xa6) & standby::kMask;
            const auto after = standby::set(transport(), snap, armed);
            if (bits != (armed ? 0 : standby::kMask)) {
                detail << "Verified standby GPIO output readback: A6=" << e1core::hex8(after) << '\n';
                logging::persist(logging::Level::Info, "standby", armed ? "Firmware timer armed" : "Firmware timer disarmed");
            }
            result = SANE_STATUS_GOOD;
        }
    } catch (const std::bad_alloc&) {
        if (e1_wrote) journal_->record(SessionEvent::E1_FAILED);
        calibration_ = CalibrationResult{};
        result = SANE_STATUS_NO_MEM;
        logging::log_text(logging::Level::Warning, "standby", "Insufficient memory for standby operation");
    } catch (const std::exception& error) {
        if (e1_wrote) journal_->record(SessionEvent::E1_FAILED);
        calibration_ = CalibrationResult{};
        logging::log_text(logging::Level::Warning, "standby", error.what());
    } catch (...) {
        if (e1_wrote) journal_->record(SessionEvent::E1_FAILED);
        calibration_ = CalibrationResult{};
        close_transport();
        journal_.reset();
        throw;
    }
    // No scan took place; preserve valid calibration and existing provenance
    // on success instead of using release()'s failed-acquisition policy.
    close_transport();
    journal_.reset();
    return result;
}

void MaterialAcquirer::note_cold_home()
{
    // Cold HOME after lost provenance uses the normal bounded
    // referencing path, not a fabricated prior LockPosition.
    if (!journal_->clear_to_start() || journal_->carriage_at_lock_stop() ||
        journal_->carriage_at_recovery_stop())
        ensure(journal_->record(SessionEvent::HOME_COLD_OBSERVED), "Cannot record live HOME state");
}

SANE_Status MaterialAcquirer::admit(const CalibrationResult& previous, ScanProfile area,
                                    MainStartMode image, unsigned connection, bool& reuse,
                                    std::string& reason)
{
    try {
        TransactionsE1Link link(transport());
        logging::LogStream detail(logging::Level::Debug, "e1");
        const auto snap = e1core::snapshot(link, detail, "Scanner live admission");
        const auto inspected = inspect_home_recovery(snap);
        const auto state = e1core::classify_snapshot(snap);
        const bool rested = e1core::matches_rested_session(snap, e1core::RestedEnd::COMPLETED) ||
                            e1core::matches_rested_session(snap, e1core::RestedEnd::CANCELLED);
        // Observed (USB): the second/third scans reuse calibration
        // within the same mode/profile. One result per SANE handle,
        // without a timer; live session and transport continuity matter.
        const auto profile = session_profile(area);
        reuse = !previous.shading.bulk_bytes.empty() &&
                supports_calibration_reuse(area, image) &&
                previous.area == area && previous.mode == image &&
                connection != 0 && connection == calibrated_connection_ &&
                journal_->last_state() == SessionEvent::SCAN_RESTED &&
                e1core::matches_rested_session(snap, e1core::RestedEnd::COMPLETED, &profile);
        if (reuse)
            reuse = e1core::read_reg(link, 0x04) ==
                    (image == MainStartMode::GRAY ? 0x2a : 0x22);
        if (inspected == HomeRecoveryInspection::OFF_HOME_COLD) {
            if (journal_->recovery_since_scan()) {
                reason = "Repeated recovery refused in this process";
                return SANE_STATUS_ACCESS_DENIED;
            }
            recovery_pending_ = true;
        } else if (inspected == HomeRecoveryInspection::HOME_IDLE &&
                   state == e1core::E1State::COLD) {
            note_cold_home();
        } else if (inspected == HomeRecoveryInspection::ACTIVE ||
                   !journal_->clear_to_start()) {
            // An E1 snapshot alone does not establish a mechanical origin.
            reason = "Active or unrecognized session; power-cycle at rest before retrying";
            return SANE_STATUS_IO_ERROR;
        } else if (!e1core::matches_e1_any_feed_flag(snap) && !rested) {
            reason = "Unknown controller state; power-cycle at rest before retrying";
            return SANE_STATUS_IO_ERROR;
        }
        // The timer must be disarmed before *any* motor-capable path,
        // including direct calibration reuse. Cold state has GPIO inputs;
        // the existing cold E1 preparation sets the outputs before motion.
        if (standby::configured_idle(snap)) {
            const auto after = standby::set(transport(), snap, false);
            if ((snap.get(0xa6) & standby::kMask) != standby::kMask) {
                detail << "Verified standby GPIO output readback: A6=" << e1core::hex8(after) << '\n';
                logging::persist(logging::Level::Info, "standby", "Firmware timer disarmed before acquisition");
            }
        }
    } catch (const std::exception& error) {
        diagnostics::note_unless_refusal("scan", OPTICBOOK4800_SITE);
        reason = std::string("Initial inspection or standby disarm failed; previous session unchanged, no motion requested: ") +
                 error.what();
        return SANE_STATUS_IO_ERROR;
    }
    return SANE_STATUS_GOOD;
}

SANE_Status MaterialAcquirer::recover(std::string& reason, const std::atomic<bool>& cancel)
{
    if (cancel.load()) return SANE_STATUS_CANCELLED;
    try {
        const int result = recover_home(*journal_, transport(), clock());
        if (result != 0) {
            reason = "HOME recovery did not complete; session state " + state_text(*journal_);
            return SANE_STATUS_IO_ERROR;
        }
        // On the standard path, the next normal LockPosition verifies
        // the origin; never retry recovery during this acquisition.
        if (cancel.load()) return SANE_STATUS_CANCELLED;
        // Separate simulation fault/traffic accounting for the recovery and scan.
        // The real transport hooks are no-ops.
        const auto problem = after_acquisition();
        if (!problem.empty()) {
            reason = problem;
            return SANE_STATUS_IO_ERROR;
        }
        before_acquisition();
    } catch (const std::exception& error) {
        diagnostics::note_unless_refusal("scan", OPTICBOOK4800_SITE);
        reason = error.what();
        return SANE_STATUS_IO_ERROR;
    }
    return SANE_STATUS_GOOD;
}

SANE_Status MaterialAcquirer::acquire(ImageMode mode, std::uint32_t dpi, const PixelRect& rect,
                                      const FramePublisher& publish, std::string& reason,
                                      const std::atomic<bool>& cancel)
{
    using Clock = ScanTimeline::Clock;
    // Exceptions recorded by the components belong to one acquisition.
    diagnostics::clear_recorded_exception();
    // Durations run from the start of prepare(), the request's first action.
    const Clock::time_point start =
        request_start_ == Clock::time_point() ? Clock::now() : request_start_;
    request_start_ = Clock::time_point();
    SANE_Status status = SANE_STATUS_IO_ERROR;
    try {
        if (journal_) journal_->timeline().begin(start);
        logging::log(logging::Level::Info, "scan",
                     std::string("Request: mode ") + mode_name(mode) + ", " +
                     std::to_string(dpi) + " dpi");
        status = acquire_session(mode, dpi, rect, publish, reason, cancel);
    } catch (const std::bad_alloc&) {
        // Nothing may leave the acquisition unreported: the journal still
        // holds the persistent log here, the worker's handler would be late.
        status = SANE_STATUS_NO_MEM;
        log_caught_exception(journal_.get(), OPTICBOOK4800_SITE);
        diagnostics::assign_text(reason, "unexpected exception: out of memory");
    } catch (...) {
        status = SANE_STATUS_IO_ERROR;
        log_caught_exception(journal_.get(), OPTICBOOK4800_SITE);
        diagnostics::assign_text(reason, "unexpected exception (see the exception line above)");
    }

    // An exception a component turned into a refusal is reported once, here
    // at the latest (the scan failure report normally does it first), with
    // the final session event.
    diagnostics::report_recorded_exception(
        nullptr, journal_ && journal_->last_state() != SessionEvent::NONE ?
                 event_name(journal_->last_state()) : nullptr);
    report_result(status, reason, Clock::now());
    return status;
}

void MaterialAcquirer::report_result(SANE_Status status, const std::string& reason,
                                     std::chrono::steady_clock::time_point end) noexcept
{
    // release() drops the scanner lock and with it the log file, so the whole
    // report is made here, while the journal and its sink are still alive. The
    // same lines reach the console and the persistent scanner.log.
    try {
        std::string total;
        if (journal_ && journal_->timeline().begun()) {
            const ScanTimeline& timeline = journal_->timeline();
            const ScanTimeline::Outcome outcome =
                status == SANE_STATUS_GOOD ? ScanTimeline::Outcome::COMPLETE :
                status == SANE_STATUS_CANCELLED ? ScanTimeline::Outcome::CANCELLED :
                                                  ScanTimeline::Outcome::FAILED;
            logging::log(logging::Level::Info, "scan", "Duration: " + timeline.phases(end, outcome));
            const std::string cancellation = timeline.cancellation();
            if (!cancellation.empty())
                logging::log(logging::Level::Info, "scan", "Cancellation completed in " + cancellation);
            total = " (" + timeline.total(end) + ")";
        }

        if (status == SANE_STATUS_GOOD)
            logging::log(logging::Level::Info, "scan", "Result GOOD" + total);
        else if (status == SANE_STATUS_CANCELLED)
            logging::log(logging::Level::Info, "scan", "Result CANCELLED" + total);
        else
            logging::log(logging::Level::Error, "scan",
                         std::string("Result ") + status_name(status) + total + ": " + reason);
    } catch (...) {
        // A string could not be built (out of memory). The outcome must not
        // go unreported: say it from fixed buffers, without the durations.
        char line[192];
        std::snprintf(line, sizeof line, "Result %s: %.120s", status_name(status), reason.c_str());
        logging::log_text(status == SANE_STATUS_GOOD || status == SANE_STATUS_CANCELLED ?
                          logging::Level::Info : logging::Level::Error, "scan", line);
    }
}

SANE_Status MaterialAcquirer::acquire_session(ImageMode mode, std::uint32_t dpi, const PixelRect& rect,
                                              const FramePublisher& publish, std::string& reason,
                                              const std::atomic<bool>& cancel)
{
    // Consume the handle's previous result. Only a successful complete
    // request can put it back; cancellation, I/O errors, recovery and
    // partial calibration therefore all invalidate it.
    CalibrationResult previous = std::move(calibration_);
    calibration_ = CalibrationResult{};
    if (cancel.load()) return SANE_STATUS_CANCELLED;
    const MainStartMode image = hardware_mode(mode);
    const ScanProfile area = calibration_profile(dpi);
    const auto plan = make_scan_plan(area, image, dpi, rect);
    auto output = std::make_shared<MemoryOutput>();
    output->prepare_exact(static_cast<std::size_t>(plan.frame.declared_bytes));
    ProgressiveFrame presentation(plan, output, publish, cancel);
    before_acquisition();
    const auto connection = connection_id();
    bool reuse = false;
    const SANE_Status admitted = admit(previous, area, image, connection, reuse, reason);
    if (admitted != SANE_STATUS_GOOD) return admitted;
    if (recovery_pending_) {
        reuse = false;
        const SANE_Status recovered = recover(reason, cancel);
        if (recovered != SANE_STATUS_GOOD) return recovered;
    }
    // LockPosition, or the origin kept after LOCK_RESTED only if the idle
    // E1 state it left is read again; see referencing_decision().
    // Hardware and simulation share the same cancellation contract.
    int status;
    CalibrationResult fresh;
    SANE_Status published = SANE_STATUS_IO_ERROR;
    const auto image_complete = [&] {
        if (cancel.load()) {
            published = SANE_STATUS_CANCELLED;
            return;
        }
        try {
            published = presentation.finish();
        } catch (const std::bad_alloc&) {
            log_caught_exception(journal_.get(), OPTICBOOK4800_SITE);
            published = SANE_STATUS_NO_MEM;
        } catch (const std::runtime_error& error) {
            // The project's channel for refusals: the message is the cause.
            diagnostics::assign_text(reason, error.what());
            published = SANE_STATUS_IO_ERROR;
        } catch (...) {
            // Host-side image processing; the pipeline still returns the
            // carriage to HOME afterwards.
            log_caught_exception(journal_.get(), OPTICBOOK4800_SITE);
            diagnostics::assign_text(reason, "host image processing failed (unexpected exception)");
            published = SANE_STATUS_IO_ERROR;
        }
    };
    try {
        status = acquire_scan(*journal_, transport(), *output, plan,
                              ScanReferencing(&clock()), &cancel, nullptr,
                              reuse ? &previous : nullptr, &fresh, image_complete);
    } catch (const std::runtime_error& error) {
        // Do not promote an interrupted intermediate record to a safe
        // state, even if the C++ exception did not originate in libusb.
        // A runtime_error is the project's channel for refusals: its message
        // is the cause.
        reason = std::string(error.what()) + "; session state " + state_text(*journal_);
        return SANE_STATUS_IO_ERROR;
    } catch (...) {
        // Anything else is unexpected: keep its type and catch site.
        log_caught_exception(journal_.get(), OPTICBOOK4800_SITE);
        reason = "unexpected exception; session state " + state_text(*journal_);
        return SANE_STATUS_IO_ERROR;
    }
    if (status == 2) {
        reason = "worker stopped safely; session state " + state_text(*journal_);
        const auto problem = after_acquisition();
        if (!problem.empty()) {
            reason = problem;
            return SANE_STATUS_IO_ERROR;
        }
        return SANE_STATUS_CANCELLED;
    }
    if (status != 0) {
        // acquire_scan() has already logged the failure diagnostics.
        reason = failure_reason(*journal_);
        return SANE_STATUS_IO_ERROR;
    }
    const std::string problem = after_acquisition();
    if (!problem.empty()) {
        reason = problem;
        return SANE_STATUS_IO_ERROR;
    }
    if (published != SANE_STATUS_GOOD) return published;
    if (reuse) calibration_ = std::move(previous);
    else if (!fresh.shading.bulk_bytes.empty()) {
        calibration_ = std::move(fresh);
        calibrated_connection_ = connection;
    }
    completed_request_ = true;
    return SANE_STATUS_GOOD;
}

void MaterialAcquirer::release()
{
    if (!completed_request_) calibration_ = CalibrationResult{};
    close_transport();
    journal_.reset();
}

} // namespace opticbook4800
