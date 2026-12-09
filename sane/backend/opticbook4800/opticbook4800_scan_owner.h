// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_SCAN_OWNER_H
#define BACKEND_OPTICBOOK4800_SCAN_OWNER_H

/**
 * @file
 * @brief Scan session owner: state guards around a restricted port.
 *
 * The owner verifies register and status evidence before and after every
 * stage; the borrowed port issues the fixed USB sequences. No device opener
 * is supplied here.
 */

#include "opticbook4800_calibration.h"
#include "opticbook4800_exception_report.h"
#include "opticbook4800_scan_pipeline.h"
#include "opticbook4800_scan_observer.h"
#include "opticbook4800_scan_setup.h"

#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <vector>

namespace opticbook4800 {

/** @brief One external AFE register value (9 bits, address 0..7). */
struct AfeReferenceWord {
    std::uint8_t address;
    std::uint16_t value;
};

/** Three capture-derived calibration control states, not ordered USB scripts. */
enum class ScanCalibrationControls { PRELIMINARY, DARK, BRIGHT };

/**
 * @brief One borrowed, serially owned session for setup, observation and staging.
 *
 * Use the SAME instance for ScanSetup, ScanRegisterObserver and this
 * owner. The implementation must serialize every request, including
 * calibration, shading and image I/O, on a single exclusive USB session.
 * Each read must be a validated complete response, never a cached value.
 *
 * Every stage method sends only its own fixed sequence, at most once, and
 * returns false after any refused, short or ambiguous transfer. None may
 * retry, send SCANRESET, or attempt to stop or return the carriage.
 * AFE words are written by the owner through the checked AfeUsbWriter.
 */
class ScanOwnerPort : public ScanSetupPort,
                            public ScanRegisterReader,
                            public AfeUsbPort,
                            public CalibrationStartPort,
                            public CalibrationScanClearPort,
                            public CalibrationUsbPort,
                            public ShadingUsbPort {
public:
    virtual ~ScanOwnerPort() = default;
    /** @copydoc ScanRegisterReader::read_register */
    virtual bool read_register(std::uint8_t address,
                               std::uint8_t& value) override = 0;
    /** @return Exactly length acknowledged bytes or an error; no retry. */
    virtual int write_sensor_pairs(const std::uint8_t* pairs,
                                   unsigned length) = 0;
    /**
     * @brief Power the motor phases and lamp for the calibrated session.
     *
     * Called once, after the pipeline's motion interlock, with the carriage
     * reported at HOME and idle. Establishes REG02=78, REG03=10,
     * the profile's REG22/23 and GPIO latch. Must not issue REG0F.
     */
    virtual bool enter_powered_calibration_session() = 0;
    /**
     * @brief One bounded forward feed from HOME to the calibration position.
     *
     * Motor-active: loads the motor tables and issues one REG0F. Returns
     * true only after the feed has finished and the motor is reported
     * inactive away from HOME. A timeout is NOT evidence of a stop.
     */
    virtual bool feed_to_calibration_position() = 0;
    /**
     * @brief Stage REG01/02/03/04/05 and buffers for a calibration group.
     *
     * Resulting REG01/02/03/04: PRELIMINARY 02/00/10/62, DARK 02/00/00/62,
     * BRIGHT 22/10/10/62, all with REG05=40. PRELIMINARY and DARK leave
     * the motor phases unpowered; BRIGHT powers them for a moving read.
     * Must not set REG01.SCAN or issue REG0F.
     */
    virtual bool enter_calibration_controls(
        ScanCalibrationControls controls) = 0;
    /**
     * @brief Per-line window/buffer staging and counter clear, steps 0..4.
     *
     * Leaves the PRELIMINARY control state unchanged. Must not set
     * REG01.SCAN or issue REG0F.
     */
    virtual bool prepare_calibration_line(unsigned step) = 0;
    /**
     * @brief One bounded forward feed to the image start, then REG02=30.
     *
     * Motor-active: one REG0F after the seven calibration stages, or
     * a fully restored result at referenced HOME. On
     * success REG01.SCAN is clear, the motor is inactive away from HOME,
     * the main motor tables are loaded and REG02=0x30 (checked by the owner).
     */
    virtual bool position_calibrated_head() = 0;
    /**
     * Restores a matching completed calibration at referenced powered HOME.
     * @pre Initial AFE setup is complete; no session movement has occurred.
     * @return True only after checked final AFE, layout and shading writes.
     */
    virtual bool restore_calibration(const CalibrationResult&) { return false; }
    /**
     * @brief Stage the final main-image register state without motion.
     *
     * Must not write REG01.SCAN, REG02, GPIO, REG0F or motor tables.
     * The owner verifies the selected main-image reference with SCAN clear.
     */
    virtual bool stage_main_image_registers() = 0;
    /** @brief One-shot main start: REG01.SCAN, then a single REG0F. */
    virtual bool trigger_main_image() = 0;
    /**
     * @brief Wait read-only for REG41.SCANFSH before clearing SCAN/lamp.
     *
     * A complete bulk image alone is insufficient. If the finished flag
     * cannot be observed within the bounded wait, issue no more writes.
     * This is NOT a motor stop: the automatic return may still be active.
     */
    virtual bool clear_main_scan_enable() = 0;
    /**
     * @brief Passively wait a bounded time for natural HOME and motor idle.
     *
     * Read-only observation only: no USB register writes, STOP, reset or
     * forced HOME. Timeout/failure is uncertain, NOT proof of a stopped motor.
     * The owner independently checks fresh status after this returns true.
     */
    virtual bool await_passive_home_idle() = 0;
    /**
     * @brief Remove motor phase power once HOME and idle are confirmed.
     *
     * Restores REG02=0x48 only. The controller is not back in the E1
     * profile; the next acquisition must pass runtime admission and E1 preparation.
     */
    virtual bool rest_after_home() = 0;
};

/**
 * @brief Data-only decision boundary for the calibration AFE words.
 *
 * Supplies ONLY proposed 9-bit AFE writes, in their intended order. The
 * interface has no device writer: it cannot control motors, REG0F or SCAN.
 * The owner validates every address/value and the session-wide bound
 * before the first write of each batch. There is no fallback: returning
 * false stops the session.
 */
class AfeFeedbackPolicy {
public:
    virtual ~AfeFeedbackPolicy() = default;
    /** @brief Words to write before the first one-line read. */
    virtual bool select_initial_words(std::vector<AfeReferenceWord>& words) = 0;
    /**
     * @param step One-line read index, 0..4.
     * @param raw One complete RGB sample line (6 bytes per raw pixel).
     * @param words Output ordered AFE writes for the next stage.
     * @return False if a decision cannot be justified; no write then occurs.
     */
    virtual bool select_feedback_words(
        unsigned step, const std::vector<std::uint8_t>& raw,
        std::vector<AfeReferenceWord>& words) = 0;
    /** @brief Words to write before the 32-line dark read. */
    virtual bool select_dark_words(std::vector<AfeReferenceWord>& words) = 0;
    /** @brief Words to write before the 48-line bright read. */
    virtual bool select_bright_words(std::vector<AfeReferenceWord>& words) = 0;
};

/**
 * @brief Diagnostic snapshot of the last refused owner check.
 *
 * Uses existing reads. `request_failed` distinguishes failed transport/port
 * calls from mismatched values (`observed & mask` against `expected`;
 * zero mask compares the whole value).
 */
struct ScanOwnerRefusal {
    const char* check = nullptr;  ///< Helper that refused; null: none recorded.
    const char* field = nullptr;  ///< Register or status field.
    int address = -1;             ///< Register address, or -1.
    int expected = -1;            ///< Expected value under `mask`, or -1.
    int observed = -1;            ///< Value read (unmasked), or -1.
    unsigned mask = 0xff; ///< Compared bit mask; zero is used for unmasked counter or software diagnostics.
    bool request_failed = false;  ///< No valid answer: not a device value.
};

/** Last accepted owner transition; FAILED is terminal. */
enum class ScanOwnerPhase {
    NEW, E1_VERIFIED, SENSOR_READY, POWERED_READY,
    POSITIONED, MAIN_READY, MAIN_STARTED, IMAGE_COMPLETE, HOME_CONFIRMED, FAILED
};

/**
 * @brief Concrete, single-use owner for a selected scan profile.
 *
 * Guards the stages from prepared idle E1 through calibration, positioning,
 * image transfer and natural HOME return. The runtime owns cold initialization.
 * GPIO pin reads are never compared with output-latch values.
 *
 * Also implements the four CalibrationActions callbacks.
 * CalibrationStart still exclusively owns REG01.SCAN and REG0F for the
 * seven calibration starts. AFE values come from an independent data-only
 * policy; this class validates and writes the 33 feedback words in order.
 *
 * Every failure latches this instance, including failures after partial
 * writes. There is no retry, emergency STOP or speculative return; an
 * uncertain failure must be reconciled outside this owner.
 */
class ScanOwner final : public ScanHardwareStages,
                                public CalibrationActions {
public:
    /**
     * @param plan The same validated immutable plan as the port; it outlives this owner.
     * @param cached Valid matching calibration selected by the session owner,
     * or null for a full calibration; borrowed for this owner's lifetime.
     */
    ScanOwner(ScanOwnerPort& port,
                                ScanSetup& setup,
                                AfeFeedbackPolicy& feedback,
                                const ScanPlan& plan,
                                const CalibrationResult* cached = nullptr)
        : port_(port), area_(plan.area), image_(plan.mode), plan_(plan),
          setup_(setup), feedback_(feedback),
          observer_(port), calibration_(*this, port, port, port, port, plan.area,
                                       plan.raw_x0, plan.frame.width_pixels),
          cached_(cached) {}

    /**
     * @brief Verifies the already prepared idle E1 and unchanged sensor registers.
     * Unlike the runtime, this owner does not initialize a cold device.
     */
    bool verify_or_prepare_idle_e1() override;
    /** @return Whether mode matches the selected owner configuration, without hardware access. */
    bool supports_mode(MainStartMode mode) const noexcept override;
    /** @copydoc ScanHardwareStages::configure_sensor_afe_buffers */
    bool configure_sensor_afe_buffers(MainStartMode mode) override;
    /** @copydoc ScanHardwareStages::read_motor_audit_status */
    bool read_motor_audit_status(MotorAuditStatus& status) override;
    /**
     * @brief Completes the powered calibration and then positions the head for the main image.
     * @return True only after calibration and the checked feed to image start succeed.
     */
    bool calibrate_and_position(MainStartMode mode) override;
    /** @copydoc ScanHardwareStages::prepare_main_image */
    bool prepare_main_image(MainStartMode mode) override;
    /** @copydoc ScanHardwareStages::read_main_ready_snapshot */
    bool read_main_ready_snapshot(MainStartSnapshot& snapshot) override;
    /** @copydoc ScanHardwareStages::start_main_image */
    bool start_main_image(MainStartMode mode) override;
    /** @copydoc ScanHardwareStages::read_main_start_snapshot */
    bool read_main_start_snapshot(MainStartSnapshot& snapshot) override;

    // Restricted transitions also used by the supervised position probe.
    /**
     * @brief Applies the sensor delta after the caller has prepared timing.
     * @pre Owner E1 verification and ScanSetup timing preparation have succeeded.
     */
    bool configure_sensor_afe_buffers();
    /**
     * @brief Enters and verifies the checked powered session state before AFE setup.
     * @pre The caller has passed the motion interlock; failure may require recovery.
     */
    bool prepare_powered_calibration_session();
    /**
     * @brief Checks the calibration state and feeds to the main image position.
     * @pre The caller has completed the bright read, SCAN clear and shading upload.
     */
    bool position_after_calibration();
    /** @brief Stages and verifies the main register state without triggering a scan. */
    bool prepare_main_image();
    /** @brief Starts the main acquisition after fresh readiness checks; no retry. */
    bool start_main_image();
    /** @copydoc ScanHardwareStages::finish_main_image */
    bool finish_main_image() override;
    /** @copydoc ScanHardwareStages::confirm_home_idle_and_rest */
    bool confirm_home_idle_and_rest() override;

    // CalibrationActions: use this same object as the calibration owner.
    // CalibrationStart still exclusively owns geometry, SCAN and REG0F.
    /** @copydoc CalibrationActions::prepare_preliminary */
    bool prepare_preliminary(unsigned step, std::uint32_t width) override;
    /** @copydoc CalibrationActions::finish_preliminary */
    bool finish_preliminary(unsigned step,
                            const std::vector<std::uint8_t>& raw) override;
    /** @copydoc CalibrationActions::prepare_dark */
    bool prepare_dark(std::uint32_t width) override;
    /** @copydoc CalibrationActions::prepare_bright */
    bool prepare_bright(std::uint32_t width) override;

    /** @return Calibration state owned by this instance; valid for its lifetime. */
    const Calibration& calibration() const noexcept { return calibration_; }
    /** Only a completed fresh calibration supplies a new table. */
    ShadingUpload take_calibration_table() { return calibration_.take_result(); }
    ScanOwnerPhase phase() const noexcept { return phase_; }
    /** True after a potentially state-changing owner operation was attempted. */
    bool write_attempted() const noexcept { return write_attempted_; }
    /** Completed calibration AFE writes, excluding the eight initial words. */
    unsigned feedback_writes() const noexcept { return feedback_writes_; }
    /** @brief Diagnostics only: the last refused check, if any. */
    const ScanOwnerRefusal& last_refusal() const noexcept { return refusal_; }

private:
    /** True while the owner has not entered FAILED. */
    bool active() const noexcept;
    /** Latches FAILED on false; returns true only for success with an active owner. */
    bool accept(bool success) noexcept;
    /** Names the helper whose checks follow; restores the outer one. */
    class CheckScope final {
    public:
        CheckScope(ScanOwner& owner, const char* name) noexcept
            : owner_(owner), outer_(owner.checking_) { owner.checking_ = name; }
        ~CheckScope() { owner_.checking_ = outer_; }
        CheckScope(const CheckScope&) = delete;
        CheckScope& operator=(const CheckScope&) = delete;
    private:
        ScanOwner& owner_;
        const char* outer_;
    };
    /**
     * Stores diagnostic details of a rejected check and returns false; does not access the
     * device.
     */
    bool refuse(const char* field, int address, int expected, int observed,
                unsigned mask, bool request_failed) noexcept;
    /**
     * Refuses because of an exception; call only from a catch handler.
     * Runtime errors are ordinary refusals, optionally recorded with @p refusal.
     * Unexpected software exceptions retain type, message and catch site and
     * use kUnexpectedExceptionReason. Returns false.
     */
    bool refuse_exception(const char* file, int line, const char* function,
                          const char* refusal = nullptr) noexcept
    {
        if (diagnostics::note_unless_refusal("scan", file, line, function)) {
            if (refusal) refuse(refusal, -1, -1, -1, 0, false);
            return false;
        }
        return refuse(diagnostics::kUnexpectedExceptionReason, -1, -1, -1, 0, false);
    }
    /**
     * Checks a supplied snapshot for idle HOME, expected REG02 and zero counters; records the
     * first refused field.
     */
    bool idle_status_checked(const MotorAuditStatus& status, std::uint8_t reg02);
    /** Reads and compares one full register byte; records mismatch or missing response. */
    bool matches(std::uint8_t address, std::uint8_t expected);
    /** One expected register byte of a guard table. */
    struct RegisterCheck {
        /** The register must read exactly @p expected. */
        RegisterCheck(std::uint8_t register_address, std::uint8_t expected) noexcept
            : address(register_address), value(expected), pin_levels(false) {}
        /** GPIO (REG6C/6D): the read must succeed; pin levels are never compared. */
        static RegisterCheck pins(std::uint8_t register_address) noexcept
        {
            RegisterCheck check(register_address, 0);
            check.pin_levels = true;
            return check;
        }

        std::uint8_t address;
        std::uint8_t value;  ///< Expected byte; ignored for a pin read.
        bool pin_levels;
    };
    /**
     * Checks @p checks in table order with one fresh read each and stops at the first refusal,
     * like the equivalent chain of && conditions (same reads, same order).
     */
    bool matches_all(std::initializer_list<RegisterCheck> checks);
    bool matches_all(const std::vector<RegisterCheck>& checks);
    bool matches_all(const RegisterCheck* first, const RegisterCheck* last);
    /** Requires a successful GPIO read; does not infer the output latch from the pin levels. */
    bool read_pin_levels(std::uint8_t address);
    /** Profile-specific registers of a calibration control group, in check order (pure). */
    std::vector<RegisterCheck> calibration_stage_checks(ScanCalibrationControls controls) const;
    /** Reference values a register group must currently hold. */
    enum class RegisterReference { E1, WINDOWS_SESSION };
    /** Whether the main-image registers are staged (REG6A then holds the main value). */
    enum class MainStaging { NOT_STAGED, STAGED };
    /** Checks the expected idle E1 motor, sensor and status evidence before session changes. */
    bool idle_e1();
    /**
     * Compares sensor registers with the Windows session values or E1 values, and requires the
     * additional session registers to be zero.
     */
    bool sensor_matches(RegisterReference reference);
    /** Compares FWDSTEP/BWDSTEP against the selected Windows session or E1 reference. */
    bool motor_steps_match(RegisterReference reference);
    /** Checks the session timing register subset against the selected profile. */
    bool timing_matches();
    /**
     * Checks the powered calibration configuration and idle counters; not proof of physical or
     * electrical safety.
     */
    bool powered_matches();
    /**
     * Compares the powered control bytes, motor-driver Vref and GPIO output
     * controls with their session values (one fresh read each, fixed order).
     */
    bool powered_session_registers_match();
    /**
     * Checks stage-specific lamp, motor and sensor controls with SCAN clear before calibration
     * start.
     */
    bool calibration_controls_match(ScanCalibrationControls controls);
    /** Requires a complete pre-trigger snapshot matching the selected main-image reference. */
    bool observed_main_ready();
    /**
     * Requires successful post-trigger snapshot reads; does not require non-atomic values to
     * match.
     */
    bool observed_main_started();
    /**
     * Checks motor-inactive non-HOME positioning and relevant mode/GPIO evidence before main
     * preparation.
     */
    bool positioned_idle();
    /**
     * Checks the current calibration-position idle evidence before further calibration actions.
     */
    bool at_calibration_idle();
    /**
     * Writes the permitted AFE feedback words under the specified calibration controls; false on
     * any refused check or write.
     */
    bool write_feedback(const std::vector<AfeReferenceWord>& words,
                        ScanCalibrationControls controls);
    /**
     * Checks motor-sensitive register values for the positioning or staged-main context,
     * observing GPIO pins separately.
     */
    bool motor_sensitive_main_fields_match(MainStaging staging);

    ScanOwnerPort& port_;
    const ScanProfile area_;
    const MainStartMode image_;
    const ScanPlan& plan_;
    ScanSetup& setup_;
    AfeFeedbackPolicy& feedback_;
    ScanRegisterObserver observer_;
    Calibration calibration_;
    const CalibrationResult* cached_;
    unsigned feedback_writes_ = 0;
    ScanOwnerPhase phase_ = ScanOwnerPhase::NEW;
    bool write_attempted_ = false;
    unsigned next_preliminary_ = 0;
    bool preliminary_pending_ = false;
    /** Last admitted calibration control group, not proof of a completed read or upload. */
    enum class CalibrationProgress { NONE, PRELIMINARY, DARK, BRIGHT };
    CalibrationProgress calibration_progress_ = CalibrationProgress::NONE;
    const char* checking_ = "owner check";
    ScanOwnerRefusal refusal_{};
};

} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_SCAN_OWNER_H
