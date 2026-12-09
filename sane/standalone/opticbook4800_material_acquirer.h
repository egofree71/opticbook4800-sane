// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef OPTICBOOK4800_MATERIAL_ACQUIRER_H
#define OPTICBOOK4800_MATERIAL_ACQUIRER_H

/**
 * @file
 * @brief Material-first acquisition policy shared by the real and simulated GL845.
 *
 * Implements saneapi::Acquirer over the separately compiled scan runtime:
 * scanner lock, live read-only admission, one eligible cold off-HOME
 * recovery, calibration reuse per open handle, acquire_scan() and early
 * frame publication. The concrete transport, clock and state directory are
 * supplied by a derived class (hardware in opticbook4800_sane_backend.cpp,
 * synthetic GL845 in tests/sane/opticbook4800_sim_acquirer.h). No SANE entry
 * point, option or frame buffering lives here; see opticbook4800_sane_device.h.
 */

#include "../backend/opticbook4800/opticbook4800_scan_runtime.h"
#include "opticbook4800_sane_device.h"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#if !defined(OPTICBOOK4800_ENABLE_HOME_RECOVERY_USB)
#error "The material acquirer requires HOME recovery support"
#endif

namespace opticbook4800 {

/** Hardware acquisition of each SANE mode: Black & White is thresholded gray. */
MainStartMode hardware_mode(ImageMode mode);

/**
 * @brief The standard material-first acquisition of one open SANE handle.
 *
 * prepare() runs in sane_start(): it takes the scanner lock (bounded 200-ms
 * wait for a button poll) and opens the transport, before any USB request.
 * acquire() runs in the worker: live admission from a read-only snapshot,
 * at most one cold off-HOME recovery per process episode, then
 * acquire_scan(). At most one calibration result is retained, only after a
 * successful complete request on the same USB attachment.
 */
class MaterialAcquirer : public saneapi::Acquirer {
public:
    PlatenGeometry geometry(std::uint32_t dpi) const override;
    SANE_Status prepare(std::string& reason) override;
    /**
     * Acquires one page. Logs the request (mode, dpi) and, before the scanner
     * lock is released, the outcome with its reason to scanner.log, so a failed
     * scan always leaves a persistent cause.
     */
    SANE_Status acquire(ImageMode mode, std::uint32_t dpi, const PixelRect& rect, const FramePublisher& publish,
                        std::string& reason, const std::atomic<bool>& cancel) override;
    void release() override;
    bool supports_standby() const override { return true; }
    SANE_Status presence(unsigned& connection) override;
    SANE_Status standby(bool armed) override;

protected:
    /** Directory holding the installer-provisioned scanner.lock. */
    virtual const char* state_directory() = 0;
    /** Opens the exclusive transport; throws ScannerUsbAccessDenied or another exception. */
    virtual void open_transport() = 0;
    virtual void close_transport() = 0;
    virtual ScanUsbTransactions& transport() = 0;
    virtual LockPositionClock& clock() = 0;
    /** Identifies the USB attachment (0 = unknown); a change invalidates calibration reuse. */
    virtual unsigned connection_id() const noexcept = 0;
    /** Enumerates without opening or claiming USB; zero means absent. */
    virtual SANE_Status enumerated_connection(unsigned& connection) = 0;
    /** Version of the USB library for the environment banner; the simulation has none. */
    virtual const char* usb_library_version() const noexcept { return "simulation"; }
    /** Offline fixtures only: reset process provenance under the lock. */
    virtual bool fresh_session() const { return false; }
    /** Offline fixtures only: owner-private lock directory. */
    virtual bool private_fixture() const { return false; }
    /** Simulation accounting hooks; no-ops for the real transport. */
    virtual void before_acquisition() {}
    virtual std::string after_acquisition() { return std::string(); }

private:
    /** Common exclusive admission; log refusals in the actual operation context. */
    SANE_Status prepare(std::string& reason, bool standby_operation);
    /// Invalidate retained mechanical provenance after a verified cold HOME snapshot.
    void note_cold_home();
    /**
     * Live read-only admission before any write. Decides calibration reuse
     * and whether the one standard recovery is pending.
     * @return GOOD to continue; otherwise the refusal status, with @p reason.
     */
    SANE_Status admit(const CalibrationResult& previous, ScanProfile area, MainStartMode image,
                      unsigned connection, bool& reuse, std::string& reason);
    /** Runs the pending recovery once; never retried within this acquisition. */
    SANE_Status recover(std::string& reason, const std::atomic<bool>& cancel);
    /** The acquisition proper; acquire() wraps it to report durations and the result. */
    SANE_Status acquire_session(ImageMode mode, std::uint32_t dpi, const PixelRect& rect, const FramePublisher& publish,
                                std::string& reason, const std::atomic<bool>& cancel);
    /**
     * Logs the phase durations, any cancellation time and the final result of
     * a request. Never throws: if a line cannot be built (out of memory), the
     * result is still written from fixed buffers, without the durations.
     */
    void report_result(SANE_Status status, const std::string& reason,
                       std::chrono::steady_clock::time_point end) noexcept;


    std::unique_ptr<ScanJournal> journal_;
    bool recovery_pending_ = false;
    CalibrationResult calibration_;
    unsigned calibrated_connection_ = 0;
    bool completed_request_ = false;
    /** When prepare() began; the origin of the request's durations. Epoch if unset. */
    std::chrono::steady_clock::time_point request_start_{};
};

} // namespace opticbook4800

#endif
