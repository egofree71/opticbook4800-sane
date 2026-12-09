// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_SCAN_PIPELINE_H
#define BACKEND_OPTICBOOK4800_SCAN_PIPELINE_H

/**
 * @file
 * @brief Multiresolution scan orchestration over borrowed stage and image ports.
 *
 * The standard hardware and simulation paths use the concrete checked
 * owner directly. No independent scanner opener or motor writer is supplied.
 */

#include "opticbook4800_image_usb.h"
#include "opticbook4800_motor_audit.h"
#include "opticbook4800_acquisition.h"
#include "opticbook4800_scan_plan.h"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>

namespace opticbook4800 {

/** @brief Last stage entered; does not imply a hardware state. */
enum class ScanPhase {
    NEW,
    VERIFY_E1,
    CONFIGURE_SENSOR,
    CHECK_BEFORE_MOTION,
    CALIBRATE_POSITION,
    PREPARE_MAIN_SCAN,
    CHECK_BEFORE_MAIN,
    VERIFY_MAIN_READY,
    START_MAIN_SCAN,
    VERIFY_MAIN_START,
    READ_IMAGE,
    FINISH_MAIN_IMAGE,
    VERIFY_HOME_IDLE,
    TERMINAL
};

/** @brief Terminal disposition, deliberately separate from observed HOME. */
enum class ScanDisposition {
    COMPLETE,
    IMAGE_CALLBACK_FAILED_RESTED,
    CANCELLED_RESTED,
    BLOCKED_BEFORE_MOTION,
    CANCELLED_BEFORE_MOTION,
    RECOVERY_REQUIRED
};

/** @brief One immutable summary; no automatic second scan is supported. */
struct ScanResult {
    ScanDisposition disposition; ///< Terminal outcome, not a position measurement.
    ScanPhase last_phase; ///< Last stage entered.
    std::uint64_t image_bytes; ///< Raw bytes accepted by the output sink.
};

/**
 * @brief Contract for the ordered device stages of one scan.
 *
 * The first two methods must not enable motion. Calibration/positioning may
 * involve motion, so ambiguous failures from that point require external
 * recovery rather than an automatic retry.
 * A status preflight is an interlock, not a physical stop guarantee.
 */
class ScanHardwareStages {
public:
    virtual ~ScanHardwareStages() = default;
    /** @brief Reject unsupported modes before any device callback. */
    virtual bool supports_mode(MainStartMode) const noexcept { return true; }

    /** @brief Establishes or verifies the required idle-E1 state before setup. */
    virtual bool verify_or_prepare_idle_e1() = 0;
    /**
     * @brief Prepare only known non-moving settings; no motor power or SCAN.
     *
     * In particular, the Windows REG02=0x78 session value belongs AFTER the
     * CHECK_BEFORE_MOTION interlock, not here. The seven calibration starts
     * and initial AFE are owned by the later, potentially moving stage.
     */
    virtual bool configure_sensor_afe_buffers(MainStartMode mode) = 0;
    /**
     * @brief Freshly observe status before entering a potentially moving stage.
     * @warning Return false on any failed or ambiguous read. Do not fabricate
     * zero status bytes. A separate device owner must serialize observations
     * with other USB operations and bound every read.
     */
    virtual bool read_motor_audit_status(MotorAuditStatus& status) = 0;
    /** @brief Complete calibration/positioning; MAY move the carriage. */
    virtual bool calibrate_and_position(MainStartMode mode) = 0;
    /**
     * @brief Stage final main-image settings without enabling scan or motion.
     * @warning Must not issue SCAN, MOVE, AGOHOME or motor-power changes.
     * Any such transition needs its own reviewed, synchronized stage.
     */
    virtual bool prepare_main_image(MainStartMode mode) = 0;
    /**
     * @brief Read actual ASIC registers after preparation and before scan start.
     * Must return false on a missing/failed read; each observed byte is added
     * to an initially empty snapshot. This read does not start a scan.
     */
    virtual bool read_main_ready_snapshot(MainStartSnapshot& snapshot) = 0;
    /** @brief Trigger one main scan only after the pre-start guard succeeds. */
    virtual bool start_main_image(MainStartMode mode) = 0;
    /**
     * @brief Read actual ASIC registers after main start into an empty snapshot.
     * A match to captured Windows values alone does not prove motor safety.
     */
    virtual bool read_main_start_snapshot(MainStartSnapshot& snapshot) = 0;
    /**
     * @brief Verify main acquisition completion and clear SCAN.
     * Exact reception is necessary but not sufficient. Success permits
     * image publication, not release of hardware or a new scan.
     */
    virtual bool finish_main_image() = 0;
    /** @brief Confirm passive HOME/idle and rest after the main image is complete. */
    virtual bool confirm_home_idle_and_rest() = 0;
};

/** Called once after exact image reception and verified IMAGE_COMPLETE, before HOME. */
using ImageCompleteObserver = std::function<void()>;

/** @brief Sink for raw, unaligned bytes; storage policy belongs to the implementation. */
class RawImageOutput {
public:
    virtual ~RawImageOutput() = default;
    /**
     * @brief Accepts exactly size bytes or reports failure without retry.
     * @param bytes Readable raw-data buffer for this call.
     * @param size Number of bytes offered.
     */
    virtual bool write(const std::uint8_t* bytes, std::size_t size) = 0;
};

/**
 * @brief Integrates stage ordering and exact main-image AHB/bulk reception.
 *
 * It reaches a device through the journaled shared acquisition.
 * The supplied image USB port is borrowed; no device open occurs here.
 * Once run() is entered, the instance cannot be run again. A prepared-image
 * snapshot must match before the scan trigger, and a second post-trigger
 * snapshot must match before AHB/bulk transfer. After the first possible
 * motion stage, a failure requires recovery. The optional SANE token defers
 * requests to a successful main-image packet boundary and delegates early
 * return/verification to the restricted image port. This is not an emergency motor STOP.
 *
 * @warning Cancellation flags are not asynchronous hardware interlocks.
 * The owner must serialize all hardware operations.
 */
class ScanPipeline {
public:
    /**
     * @brief Binds one acquisition to its checked stage, image transport and output interfaces.
     * @param stages Owner of the ordered device stages.
     * @param image_usb Borrowed main-image USB capability from the same session.
     * @param output Sink for unaligned raw bytes.
     * @param plan Validated immutable acquisition plan shared by all production stages.
     * @param early_cancel Optional atomic SANE cancellation token, checked at defined safe boundaries.
     * @pre Borrowed interfaces, plan and token outlive the pipeline.
     */
    ScanPipeline(ScanHardwareStages& stages, ImageUsbPort& image_usb,
                     RawImageOutput& output,
                     const ScanPlan& plan,
                     const std::atomic<bool>* early_cancel = nullptr) noexcept;
    ScanPipeline(const ScanPipeline&) = delete;
    ScanPipeline& operator=(const ScanPipeline&) = delete;

    /**
     * @brief Execute one frame of the selected profile through supplied interfaces.
     * @param observer Optional host-only frame finalization after successful finish_main_image().
     * An exception in the observer never skips HOME/rest.
     * @return COMPLETE after the full image and HOME/idle confirmation,
     *         CANCELLED_RESTED after a partial image and confirmed HOME;
     *         errors never retry or auto-recover.
     */
    ScanResult run(MainStartMode mode, const ImageCompleteObserver& observer = {});
    ScanPhase phase() const noexcept { return phase_; }

private:
    /**
     * Finalizes the single-use pipeline with the given disposition and captures the last phase
     * and byte count.
     */
    ScanResult stop(ScanDisposition disposition) noexcept;

    /** Outcome of the exact main-image transfer. */
    enum class ImageTransfer { COMPLETE, FAILED, CANCELLED_RESTED };
    /**
     * Reads the declared frame in 64-KiB blocks into the output. At a block
     * boundary a pending cancellation closes the transfer through the port's
     * checked suffix. Byte accounting is kept even if a read throws.
     */
    ImageTransfer receive_main_image(FrameAcquisition& image, std::uint64_t declared_bytes);

    ScanHardwareStages& stages_;
    ImageUsbPort& image_usb_;
    RawImageOutput& output_;

    // Requests during calibration are deferred to a known main-image block boundary.
    const std::atomic<bool>* early_cancel_;
    const ScanPlan& plan_;
    std::uint64_t image_bytes_ = 0;
    bool used_ = false;
    bool motion_possible_ = false;
    ScanPhase phase_ = ScanPhase::NEW;
};

} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_SCAN_PIPELINE_H
