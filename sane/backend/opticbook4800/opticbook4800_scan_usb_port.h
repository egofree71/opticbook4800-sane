// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_SCAN_USB_PORT_H
#define BACKEND_OPTICBOOK4800_SCAN_USB_PORT_H

/**
 * @file
 * @brief Borrowed, serialized and fail-closed GL845 scan USB port.
 *
 * Stage-checked transport for an immutable acquisition plan. The session
 * supplies exclusive real or synthetic USB access.
 */

#include "opticbook4800_exception_report.h"
#include "opticbook4800_usb_protocol.h"
#include "opticbook4800_scan_owner.h"
#include "opticbook4800_scan_journal.h"
#include "opticbook4800_usb_transport.h"
#include "opticbook4800_calibration_control.h"
#include "opticbook4800_calibration_usb.h"
#include "opticbook4800_shading_usb.h"
#include "opticbook4800_image_usb.h"
#include "opticbook4800_scan_stage_tables.h"
#include "opticbook4800_scan_start_reference.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <vector>

namespace opticbook4800 {

/** @brief Monotonic millisecond time source: steady clock or a simulator's. */
class ScanClock {
public:
    virtual ~ScanClock() = default;
    /** Monotonic timestamp in milliseconds; its epoch is unspecified. */
    virtual std::uint64_t now_ms() = 0;
};

/** Upper bound of the lamp durations kept in diagnostic reports (ten minutes). */
constexpr std::uint64_t kMaxReportedLampMs = 600000;

/**
 * @brief Calibration lamp lead of one full-scan session, for diagnostics.
 *
 * Times in ms from the caller's ScanClock; -1 when not applicable.
 */
struct ScanLampLead {
    unsigned credit_ms = 0; ///< Earlier lamp time of this run counted (<= kLampWarmupMs).
    int dark_ms = -1;       ///< Earlier lamp-off to this session's relight (credit only).
    int relit_ms = -1;      ///< Relight to the lead decision, before any pause (credit only).
    int pause_ms = -1;      ///< Pause waited before the first calibration line.
};

/** @brief Optional maintenance observer at the stationary preliminary boundary.
 * A false result ends the acquisition without further hardware writes.
 * The normal SANE backend never supplies an observer.
 */
using StationaryBoundaryObserver = bool (*)(ScanUsbTransactions&, ScanMotionJournal&);

/** Last successful pre-AHB data-ready sample; no additional USB reads. */
struct ScanDataReadySample {
    bool observed = false; ///< True only after all five status bytes were read.
    std::uint8_t reg41 = 0; ///< Last REG41 value with BUFEMPTY clear.
    std::uint32_t valid_words = 0; ///< REG42..45, in observed byte order.
};

/** @brief One single-register read, kept in memory for diagnostics only. */
struct ScanRegisterReadSample {
    unsigned ordinal = 0;      ///< 1-based among this port's register reads; 0 = empty slot.
    std::uint8_t address = 0; ///< ASIC register address.
    std::uint8_t value = 0;    ///< Meaningful only when ok.
    bool ok = false;           ///< Two bytes received with the 0x55 marker.
};

/**
 * @brief Diagnostic snapshot of a refused motor-status check with valid
 * register replies (not a transport failure).
 */
struct ScanStatusRefusal {
    const char* reason = nullptr; ///< Null: no such refusal recorded.
    int address = -1;             ///< REG40/41 (changed) or first counter register.
    int first = -1;               ///< First sample, or the counter byte read.
    int second = -1;              ///< Second sample, or the allowed high mask.
};

/**
 * @brief Bounded transport adapter for the selected hardware profile and mode.
 *
 * The full-platen profiles support RGB and hardware gray, including selected
 * rectangles. RGB calibration precedes the gray layout, feed and main batch
 * (docs/HARDWARE.md); calibration MAXWD also depends on mode at 1200 dpi.
 *
 * State-changing operations are restricted to their allowed positions in
 * the captured sequence and to their bounded counts. Register
 * batches come only from opticbook4800_scan_stage_tables.h; motor
 * tables only from the maintained curve generator. There are four REG0F
 * sites: the two bounded feeds, the seven calibration starts and the
 * main start. Reuse restores calibration at HOME and uses just the
 * positioning feed and main start. Each trigger is preceded by an
 * in-memory session transition.
 *
 * A failed, short or malformed transfer, a refused operation or an expired
 * wait permanently poisons the adapter. There is no retry, SCANRESET, host
 * STOP or commanded return to HOME: an expired wait is NOT evidence that
 * the carriage stopped, and the operator must cut external power.
 *
 * @pre Physical use through the standard runtime with exclusive ownership
 *      and its journal interlocks.
 */
class BoundedScanUsbPort final : public ScanOwnerPort,
                                        public ImageUsbPort {
public:
    /**
     * @brief Bounded transport for the selected acquisition plan.
     * @param plan Validated acquisition plan for this session (including fixed calibration profile).
     * @param usb Borrowed exclusive transport for this session.
     * @param journal In-memory motor-event recording capability.
     * @param stationary_boundary Optional maintenance observer, null in normal use.
     * @pre Transport, journal and immutable plan outlive this port.
     * @warning BINARY is not a hardware mode here.
     */
    BoundedScanUsbPort(
        ScanUsbTransactions& usb, ScanMotionJournal& journal,
        const ScanPlan& plan, StationaryBoundaryObserver stationary_boundary = nullptr)
        : usb_(usb), journal_(journal), area_(plan.area), image_(plan.mode),
          plan_(plan),
          stationary_boundary_(stationary_boundary) {}
    BoundedScanUsbPort(const BoundedScanUsbPort&) = delete;
    BoundedScanUsbPort& operator=(const BoundedScanUsbPort&) = delete;

    /** @brief Returns one validated register byte; a failed read poisons this port. */
    bool read_register(std::uint8_t address, std::uint8_t& value) override;
    /** @brief Collects stable read-only motor/counter evidence; false is not a safe stop. */
    bool read_motor_status(MotorAuditStatus& status) override;
    /** @copydoc ScanSetupPort::write_timing_pairs */
    int write_timing_pairs(const std::uint8_t* pairs, unsigned length) override;
    /** @copydoc ScanOwnerPort::write_sensor_pairs */
    int write_sensor_pairs(const std::uint8_t* pairs, unsigned length) override;
    /** @copydoc AfeUsbPort::send_afe_batch */
    int send_afe_batch(const std::uint8_t* pairs, unsigned length,
                       unsigned timeout_ms) override;

    /**
     * @brief Read-only, fail-closed preflight for the powered boundary.
     *
     * Requires all three timing batches and the 12-address sensor delta,
     * fresh idle HOME/counter evidence, pre-power motor fields and GPIO
     * output-direction settings. REG6C is sampled as pin levels only.
     * Never sends control-OUT; any failure permanently poisons this port.
     */
    bool inspect_powered_calibration_preflight();

    /**
     * @brief Minimum lamp time before the first calibration read or cached main trigger, ms.
     *
     * Software policy: 2100 ms minimum lamp lead. Observed (USB, Windows
     * RGB 300 dpi): about 2.25 s between lamp-on and the first read.
     */
    static constexpr unsigned kLampWarmupMs = 2100;

    /**
     * @brief Counts lamp time already spent in this run towards kLampWarmupMs.
     *
     * Full-scan profile, before the port has performed I/O. The
     * credit (capped at kLampWarmupMs) and actual relit time shorten the
     * remaining pause. The dark interval is measured with @p clock at
     * the session's own relight (REG03=0x10 in the powered-session batch);
     * software policy: the first calibration read or cached main trigger never comes before
     * the lamp has been lit again for as long as it was dark, up to the
     * full kLampWarmupMs. No USB request is made here.
     * @param lit_ms Earlier lamp-on duration in this run, ms.
     * @param dark_since_ms Clock time of the lamp-off that ended it.
     * @param clock Same clock; must outlive this port.
     * @return False, with no change, if the session has already begun, the
     *         mode is not FULL_SCAN or the port has failed.
     */
    bool credit_lamp_warmup(unsigned lit_ms, std::uint64_t dark_since_ms,
                            ScanClock& clock);
    /** @brief The lamp lead decided for this session (see ScanLampLead). */
    ScanLampLead lamp_lead() const noexcept;

    /** @copydoc ScanOwnerPort::enter_powered_calibration_session */
    bool enter_powered_calibration_session() override;
    /** @copydoc ScanOwnerPort::feed_to_calibration_position */
    bool feed_to_calibration_position() override;
    /** @copydoc ScanOwnerPort::enter_calibration_controls */
    bool enter_calibration_controls(ScanCalibrationControls) override;
    /** @copydoc ScanOwnerPort::prepare_calibration_line */
    bool prepare_calibration_line(unsigned step) override;
    /** @copydoc ScanOwnerPort::position_calibrated_head */
    bool position_calibrated_head() override;
    /** @copydoc ScanOwnerPort::restore_calibration */
    bool restore_calibration(const CalibrationResult& result) override;
    /** @copydoc ScanOwnerPort::stage_main_image_registers */
    bool stage_main_image_registers() override;
    /** @copydoc ScanOwnerPort::trigger_main_image */
    bool trigger_main_image() override;
    /** @copydoc ScanOwnerPort::clear_main_scan_enable */
    bool clear_main_scan_enable() override;
    /** @brief Closes an outstanding main-image transfer and verifies HOME.
     * Only at a successful packet boundary of a full-scan profile. No
     * REG0F, reset, retry, or recovery command; any fault latches failure. */
    bool cancel_image_and_rest() override;
    /**
     * @brief Poll reported HOME/idle read-only after the scan-enable clear.
     *
     * Normal: at most 600 polls separated by 50 ms, two identical
     * HOME/idle observations plus the fresh pre-rest check. Cancellation
     * keeps 120 polls separated by 250 ms and three identical observations.
     * Both have a 30-s monotonic deadline. No retry on USB errors; timeout
     * permanently blocks the session and is NOT evidence of a motor stop.
     */
    bool await_passive_home_idle() override;
    /** @copydoc ScanOwnerPort::rest_after_home */
    bool rest_after_home() override;

    /** @brief Accepts only the stage-specific SCAN transition; no arbitrary REG01 write. */
    bool write_reg01(std::uint8_t) override;
    /** @brief Issues the next guarded calibration start only after recording the session transition. */
    bool write_reg0f_one() override;
    /** @brief Reads a fresh REG01 byte via the bounded register path. */
    bool read_reg01(std::uint8_t& value) override;

    /** @copydoc CalibrationUsbPort::send_calibration_read */
    int send_calibration_read(const std::uint8_t*, unsigned, unsigned) override;
    /** @copydoc CalibrationUsbPort::receive_calibration */
    ChunkRead receive_calibration(std::uint8_t*, std::size_t, unsigned) override;
    /** @copydoc ShadingUsbPort::send_shading_header */
    int send_shading_header(const std::uint8_t*, unsigned, unsigned) override;
    /** @copydoc ShadingUsbPort::send_shading_bulk */
    int send_shading_bulk(const std::uint8_t*, std::size_t, unsigned) override;
    /** @copydoc ShadingUsbPort::read_upload_status */
    bool read_upload_status(std::uint8_t&) override;
    /** @brief Delegates a wait in milliseconds to the session transport. */
    void pause_ms(unsigned) override;
    /** @copydoc ImageUsbPort::send_image_read */
    int send_image_read(const std::uint8_t*, unsigned, unsigned) override;
    /** @copydoc ImageUsbPort::receive_image */
    ChunkRead receive_image(std::uint8_t*, std::size_t, unsigned) override;

    /** @return True if the port is poisoned; further operations are refused. */
    bool failed() const noexcept;
    /** Last local failure category; no additional USB access is performed. */
    const char* failure_reason() const noexcept;
    /** The last failing USB length/status and its expected value, if captured. */
    int failure_actual() const noexcept;
    /**
     * Expected value or transfer count associated with the first recorded refusal;
     * interpretation depends on failure_reason().
     */
    int failure_expected() const noexcept;
    /**
     * @brief Diagnostic register address whose
     * single-register read (C0/04/008E, index=(REG<<8)|22) failed, or -1, and
     * the 1-based ordinal of that read among all register reads of this port.
     * Recorded in memory when the read fails; no USB request involved.
     */
    int failure_register() const noexcept;
    /** Ordinal of the failing single-register read, or zero when none is recorded. */
    unsigned failure_register_read() const noexcept;
    /** Capacity of the in-memory register-read history. */
    static constexpr std::size_t kRecentRegisterReads = 16;
    /**
     * @brief Last register reads, oldest first, including any value that
     * caused a guard refusal. No additional I/O.
     */
    std::array<ScanRegisterReadSample, kRecentRegisterReads>
    recent_register_reads() const noexcept;
    /** @brief The status refusal that latched this port, if it was one. */
    ScanStatusRefusal status_refusal() const noexcept;
    /** @brief Returns the last pre-AHB status already read by this session. */
    ScanDataReadySample last_data_ready_sample() const noexcept;
    /** Number of journaled REG0F attempts, including ambiguous USB failures. */
    unsigned move_commands() const noexcept;

private:
    // Helpers suffixed _unlocked require the caller to hold mutex_.
    // Stage-specific callers establish the allowed register values and ordering.
    /** Internal admission state for the bounded hardware sequence. */
    enum class Stage {
        PRE_POWER, POWERED, AT_CALIBRATION, PRELIMINARY, DARK, BRIGHT, CACHED_SHADING,
        POSITIONED, MAIN_STAGED, MAIN_STARTED, SCAN_CLEARED,
        HOME_CONFIRMED, RESTED
    };
    /**
     * Reads a register with exact USB reply validation and records diagnostic evidence; failure
     * poisons the port.
     */
    bool read_unlocked(std::uint8_t address, std::uint8_t& value);
    /**
     * Sends 2..64 even-numbered address/value bytes with acknowledgement.
     * Timeout is in milliseconds; returns the byte count on success or -1 on refusal/failure.
     */
    int write_pairs_unlocked(const std::uint8_t* pairs, unsigned length,
                             unsigned timeout_ms);
    /**
     * Checks the USB-core acknowledgement following an AHB read header; rejects invalid replies.
     */
    bool read_header_ack_unlocked();
    /** Packs the supplied register pairs and sends them as one checked batch. */
    bool write_batch_unlocked(const StagePair* pairs, std::size_t count);
    /** Sends and acknowledges a single register pair through the same bounded transport. */
    bool write_one_unlocked(std::uint8_t address, std::uint8_t value);
    /** Stage and word-count admission for an AFE write (no I/O). */
    bool afe_stage_allows_word_unlocked() const noexcept;
    /** Read one register; a successful USB read with a mismatched value returns false. */
    bool register_matches_unlocked(std::uint8_t address, std::uint8_t expected);
    /** Cancel cleanup: read the four-byte gamma AHB probe after SCAN clear. */
    bool cancel_cleanup_probe_unlocked(std::uint8_t& core, std::uint8_t* discard);
    /** Cancel cleanup: retain main motor control and observe power twice before lamp off. */
    bool cancel_cleanup_controls_unlocked(std::uint8_t& status);
    /**
     * Sends an AHB descriptor and its bulk payload, distinguishing logical byte count from
     * padded transfer length. Bulk size is 512..2048 bytes, in 512-byte multiples;
     * logical_bytes must be positive and no greater than the bulk size.
     * The caller selects the permitted table address and content; completion is checked.
     */
    bool upload_unlocked(std::uint32_t address, std::uint32_t logical_bytes,
                         const std::vector<std::uint8_t>& bulk);
    /**
     * Uploads the SLOW curve with the given period cap to the three scan slots, including the
     * prefix-only slot.
     */
    bool upload_scan_curve_unlocked(std::uint16_t slow_limit);
    /** Sends the ordered profile register pairs as one checked batch. */
    bool write_profiled_unlocked(const std::vector<StagePair>& pairs) {
        return write_batch_unlocked(pairs.data(), pairs.size());
    }

    /** Returns the first preliminary register batch for the current profile. */
    std::vector<StagePair> preliminary_a() const;
    /** Returns the second preliminary register batch for the current profile. */
    std::vector<StagePair> preliminary_b() const;
    /**
     * Observed (USB, Windows full-size captures): slow limit of the main
     * scan curve, also loaded before the calibration feed. 437 at 100, 150
     * and 300 dpi, 1375 at 600 dpi. At 1200 dpi the observed RGB cap is
     * 11000; the mono cap is 5500 (both observed, full platen).
     */
    std::uint16_t main_curve_cap() const noexcept {
        // RGB uses LINESEL=1; mono uses LINESEL=0 and twice the step rate.
        // Observed (USB, full platen): 11000 RGB and 5500 mono.
        return static_cast<std::uint16_t>(plan_.cap);
    }

    /** Observed: bright-stage slow limit; crop and 150 dpi 1750, full 300
     *  dpi 2625, 600 dpi 5500, 100 dpi 875 (cold capture),
     *  1200 dpi 11000 (full-platen RGB). No
     *  extrapolation is used. */
    std::uint16_t bright_curve_cap() const noexcept {
        switch (area_) {
            case ScanProfile::FULL_PLATEN_300: return 2625;
            case ScanProfile::FULL_PLATEN_600: return 5500;
            case ScanProfile::FULL_PLATEN_1200: return 11000;
            case ScanProfile::FULL_PLATEN_100: return 875;
            default: return 1750;
        }
    }

    /** Uploads the fixed RETURN curve to slots 3 and 4 for session feeds and automatic return. */
    bool upload_feed_curve_unlocked();
    /** Uploads the profile's two-entry stationary tables with the required bulk padding. */
    bool upload_stationary_tables_unlocked();
    /** Selects one of the two fixed SDRAM layouts; no caller-supplied writes. */
    bool write_memory_layout_unlocked(bool gray_layout);
    /** Checks that feed and scan counters read zero; does not issue a counter-clear command. */
    bool counters_clear_unlocked();
    /** Populate the variable register fields of the captured positioning batch. */
    void apply_positioning_fields(std::vector<StagePair>& position, const MotorFeed& feed) const;
    /** Read back only the feed/ramp fields required by the selected positioning path. */
    bool verify_positioning_unlocked(const std::vector<StagePair>& position,
                                     const MotorFeed& feed, bool cached);
    /** Expected carriage position in a stable-idle observation (REG41.HOMESNR). */
    enum class Carriage { AT_HOME, AWAY };
    /** One status sample, or three 50-ms-paced samples after actual motion. */
    enum class Settle { ONE_SAMPLE, AFTER_MOTION };
    /**
     * Fresh motor-idle and HOME observation; three paced samples after
     * feed completion or before cancellation rest. Failure poisons the port.
     */
    bool stable_idle_unlocked(Carriage carriage, Settle settle = Settle::ONE_SAMPLE);
    /**
     * Waits passively for observed motion followed by stable off-HOME idle; a missing FEEDFSH is
     * diagnostic, not a failure by itself.
     */
    bool wait_feed_unlocked();
    /**
     * Polls readiness up to max_polls; records the last data-ready evidence and poisons the port
     * on failure.
     */
    bool await_scan_data_unlocked(unsigned max_polls);
    /** Polls boundedly for inactive scan/motor status; no motor command is sent. */
    bool await_scan_idle_unlocked();
    /**
     * Durably records event before REG0F, enforces the attempt budget and poisons the port on
     * ambiguous failure.
     */
    bool move_unlocked(SessionEvent event);
    /** Waits the requested lamp lead in bounded millisecond chunks. */
    void lamp_warmup_pause_unlocked(unsigned total_ms);
    /**
     * Calculates the remaining warmup in milliseconds, accounting for valid prior lamp credit
     * and dark interval.
     */
    unsigned calibration_lamp_pause_unlocked();
    bool full_area() const noexcept { return full_platen(area_); }
    /** Exact stage-specific shading bytes: full dark, otherwise main window. */
    std::uint32_t shading_logical_bytes() const noexcept {
        return shading_logical_size(stage_ == Stage::DARK ?
            profile_rgb_frame(area_).width_pixels : plan_.frame.width_pixels);
    }

    /** Returns the shading payload length rounded up to a 512-byte transfer boundary. */
    std::uint32_t shading_bulk_bytes() const noexcept {
        return (shading_logical_bytes() + kShadingAlignmentBytes - 1u) /
            kShadingAlignmentBytes * kShadingAlignmentBytes;
    }

    /** Returns the raw main-image byte budget for the configured mode and profile. */
    std::uint32_t image_bytes() const noexcept {
        return static_cast<std::uint32_t>(plan_.frame.declared_bytes);
    }

    bool gray() const noexcept { return image_ == MainStartMode::GRAY; }
    /** Speed1 gray request: calibration keeps RGB16 but uses the mono MAXWD values. */
    bool gray_speed1() const noexcept { return gray() && area_ == ScanProfile::FULL_PLATEN_1200; }
    /** RGB for all profiles; gray for full-scan profiles (including partial plans). */
    bool image_mode_supported() const noexcept {
        return image_ == MainStartMode::RGB || (gray() && full_area());
    }

    /** @brief Latches the first failure for diagnostics; used under the mutex or during construction. */
    bool deny_unlocked(const char* reason = "guard or USB operation refused",
                       int actual = 0, int expected = 0) noexcept {
        if (!failed_) {
            failure_reason_ = reason;
            failure_actual_ = actual;
            failure_expected_ = expected;
        }

        failed_ = true;
        return false;
    }

    /**
     * @brief Latches the failure of an exception; call only from a catch handler.
     *
     * Keeps the first refusal via deny_unlocked(). Runtime errors represent
     * guard/USB failures; unexpected exceptions retain type, message and catch
     * site for the deferred failure report. No logging during USB sequences.
     * @param reason Overrides the reason of either case when not null.
     */
    bool deny_exception_unlocked(const char* file, int line, const char* function,
                                 const char* reason = nullptr) noexcept {
        const bool refusal = diagnostics::note_unless_refusal("usb", file, line, function);
        if (!reason)
            reason = refusal ? "guard or USB operation refused"
                             : diagnostics::kUnexpectedExceptionReason;
        return deny_unlocked(reason);
    }

    /** Accepts USB timeouts from 1 through 10000 milliseconds inclusive. */
    static bool timeout_valid(unsigned timeout_ms) noexcept {
        return timeout_ms >= 1 && timeout_ms <= kMaxScanTimeoutMs;
    }

    ScanUsbTransactions& usb_;
    ScanMotionJournal& journal_;
    const ScanProfile area_;
    const MainStartMode image_;
    const ScanPlan& plan_;
    const StationaryBoundaryObserver stationary_boundary_;
    mutable std::recursive_mutex mutex_;
    Stage stage_ = Stage::PRE_POWER;
    bool failed_ = false;
    const char* failure_reason_ = "none";
    int failure_actual_ = 0;
    int failure_expected_ = 0;
    int failure_register_ = -1;
    unsigned failure_register_read_ = 0;
    unsigned register_reads_ = 0;
    std::array<ScanRegisterReadSample, kRecentRegisterReads> recent_reads_{};
    ScanStatusRefusal status_refusal_{};
    ScanDataReadySample last_data_ready_sample_{};
    unsigned timing_batches_ = 0;
    ScanLampLead lamp_lead_{};  ///< See credit_lamp_warmup().
    ScanClock* lamp_clock_ = nullptr;  ///< Non-null only with a credit.
    std::uint64_t dark_since_ms_ = 0;
    std::uint64_t relight_at_ms_ = 0;
    bool sensor_written_ = false;
    unsigned afe_words_ = 0;
    unsigned calibration_reads_ = 0;
    bool restored_calibration_ = false; ///< Set only after the cached table upload succeeds.
    std::uint32_t calibration_remaining_ = 0;
    /** Software milestones of one calibration line/frame.
     * NONE means no outstanding register transition; an in-progress bulk
     * read is tracked separately by calibration_remaining_.
     * failed_ is terminal even if a transfer was ambiguous.
     */
    enum class CalibrationControl : std::uint8_t { NONE, PREPARED, SCAN_ENABLED, STARTED, CLEAR_PENDING };
    CalibrationControl calibration_control_ = CalibrationControl::NONE;
    unsigned moves_ = 0;
    unsigned shading_uploads_ = 0;
    /** Header accepted (payload still due), then payload sent (status due). */
    enum class ShadingTransfer : std::uint8_t { NONE, HEADER_PENDING, STATUS_PENDING };
    ShadingTransfer shading_transfer_ = ShadingTransfer::NONE;
    unsigned shading_status_polls_ = 0;
    bool image_requested_ = false;
    bool cancelling_ = false;
    std::uint32_t image_remaining_ = 0;
};

} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_SCAN_USB_PORT_H
