// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/**
 * @file
 * @brief State guards of the multiresolution scan session around the restricted port.
 *
 * Uses the E1 and Windows logical-value oracles for every check. The USB
 * sequences themselves live in the port; this file never frames a transfer
 * other than the checked AFE words. Used by the real and synthetic acquisition.
 */

#include "opticbook4800_afe_gain.h"
#include "opticbook4800_scan_owner.h"
#include "opticbook4800_scan_session_reference.h"
#include "opticbook4800_e1_profile.h"
#include "opticbook4800_registers.h"

#include <array>
#include <stdexcept>

namespace opticbook4800 {
namespace {

std::uint8_t e1_value(std::uint8_t address)
{
    return e1_register_value(address);
}

/** The Windows session value of the area's sensor speed (Speed4, Speed2 or Speed1). */
std::uint8_t session_value(ScanProfile area, std::uint8_t address)
{
    return windows_session_value(session_profile(area), address);
}

using namespace gl845;

// Observed (USB, standard calibration/main sequence): complete REG01/REG02
// control bytes expected by this independent oracle. The port keeps its own
// programmed constants; the two sets are deliberately not shared.
constexpr std::uint8_t kScanClearControl = 0x22;            ///< REG01, SCAN clear.
constexpr std::uint8_t kRestedMotorControl = 0x48;          ///< REG02, E1/rest: phases off.
constexpr std::uint8_t kPoweredMotorControl = 0x78;         ///< REG02, powered session.
constexpr std::uint8_t kCalibrationFeedMotorControl = 0x18; ///< REG02, calibration feed.
constexpr std::uint8_t kMainMotorControl = 0x30;            ///< REG02, main scan and return.

/** REG41 bits of the HOME/idle decision; HOME/idle = PWRBIT and HOMESNR only. */
constexpr RegMask kReg41HomeIdleMask =
    REG_0x41_PWRBIT | REG_0x41_HOMESNR | REG_0x41_FEBUSY | REG_0x41_MOTORENB;
constexpr RegMask kReg41HomeIdle = REG_0x41_PWRBIT | REG_0x41_HOMESNR;

bool idle_status(const MotorAuditStatus& status, std::uint8_t reg02)
{
    return status.reg01 == kScanClearControl && status.reg02 == reg02 &&
           motor_audit_ready_before_motion(status);
}

bool powered_status(const MotorAuditStatus& status)
{
    // Software policy: not a proof of electrical safety or physical HOME.
    // Match the necessary check already used by ScanSetup::check_pre_afe.
    const auto observed = status.controller();
    return status.reg01 == kScanClearControl && status.reg02 == kPoweredMotorControl &&
           !observed.activity_reported() && observed.power_reported() &&
           status.counters_zero();
}

/** Powered, away from HOME and inactive: the state after a finished forward feed. */
bool idle_away_from_home(const MotorAuditStatus& status)
{
    const auto observed = status.controller();
    return !observed.activity_reported() && observed.power_reported() &&
           !observed.home_reported() && !observed.frontend_busy();
}

/** REG01-03 of each calibration control group (REG04 is 0x62 in all three). */
struct CalibrationControlBytes {
    std::uint8_t reg01;
    std::uint8_t reg02;
    std::uint8_t reg03;
};

CalibrationControlBytes control_bytes(ScanCalibrationControls controls)
{
    // Observed (USB, RGB 300 dpi; docs/HARDWARE.md): seven
    // REG0F start snapshots share these mode bytes, with SCAN still clear.
    switch (controls) {
        case ScanCalibrationControls::PRELIMINARY: return {0x02, 0x00, 0x10};
        case ScanCalibrationControls::DARK: return {0x02, 0x00, 0x00};
        case ScanCalibrationControls::BRIGHT: return {0x22, 0x10, 0x10};
    }

    throw std::logic_error("Unknown calibration controls");
}

/** Per-profile registers of the dark and bright stages (independent oracle). */
struct ShadingStageRegisters {
    std::uint8_t wdtime_linesel; ///< REG1E.
    std::uint8_t bufsel_dark;    ///< REG20 during the dark stage.
    std::uint8_t bufsel_bright;  ///< REG20 during the bright stage.
    std::uint16_t maxwd;         ///< REG36-37, MAXWD[17:2], RGB calibration.
    std::uint8_t stepno;         ///< REG21 STEPNO = REG24 FASTNO of the bright motion.
};

// Observed (USB, Windows full-area captures): the dark and bright stages use
// the profile window, their own REG20 and motor buffer limits. Full-size
// 150 dpi: DPISET 600, LINESEL 1, STEPNO 8. Full-size 600 dpi: DPISET 1200,
// LINESEL 3, BUFSEL 0x17/0x3C, MAXWD 0x0F5E, bright STEPNO 2. Cold 100 dpi:
// DPISET 400 (850 pixels), LINESEL 0, MAXWD 0x0B37, BUFSEL
// 0x06/0x25, bright STEPNO 0x17. Full-platen Speed1 RGB: MAXWD 0x1459 (gray:
// kFull1200MonoShadingMaxwd). These are compared, never written, here.
ShadingStageRegisters shading_stage_registers(ScanProfile area)
{
    switch (area) {
        case ScanProfile::FULL_PLATEN_100: return {0x10, 0x06, 0x25, 0x0b37, 0x17};
        case ScanProfile::FULL_PLATEN_150: return {0x11, 0x09, 0x25, 0x0ba2, 0x08};
        case ScanProfile::FULL_PLATEN_300: return {0x12, 0x11, 0x39, 0x0ce0, 0x04};
        case ScanProfile::FULL_PLATEN_600: return {0x13, 0x17, 0x3c, 0x0f5e, 0x02};
        case ScanProfile::FULL_PLATEN_1200: return {0x13, 0x1e, 0x35, 0x1459, 0x01};
        case ScanProfile::CAPTURED_CROP: break;
    }

    throw std::logic_error("The captured crop has no full-platen shading stage");
}

} // namespace

bool ScanOwner::refuse(const char* field, int address, int expected,
                                          int observed, unsigned mask,
                                          bool request_failed) noexcept
{
    // Diagnostics only: memory, no request.
    refusal_.check = checking_;
    refusal_.field = field;
    refusal_.address = address;
    refusal_.expected = expected;
    refusal_.observed = observed;
    refusal_.mask = mask;
    refusal_.request_failed = request_failed;
    return false;
}

bool ScanOwner::matches(std::uint8_t address,
                                           std::uint8_t expected)
{
    std::uint8_t value = 0;
    if (!port_.read_register(address, value))
        return refuse(nullptr, address, expected, -1, 0xff, true);
    if (value != expected) return refuse(nullptr, address, expected, value, 0xff, false);
    return true;
}

bool ScanOwner::matches_all(std::initializer_list<RegisterCheck> checks)
{
    return matches_all(checks.begin(), checks.end());
}

bool ScanOwner::matches_all(const std::vector<RegisterCheck>& checks)
{
    return matches_all(checks.data(), checks.data() + checks.size());
}

bool ScanOwner::matches_all(const RegisterCheck* first, const RegisterCheck* last)
{
    // One fresh read per entry, in table order; the first refusal stops the
    // sequence, exactly like the equivalent chain of && conditions.
    for (const RegisterCheck* check = first; check != last; ++check) {
        if (check->pin_levels) {
            if (!read_pin_levels(check->address)) return false;
        } else if (!matches(check->address, check->value)) {
            return false;
        }
    }

    return true;
}

bool ScanOwner::idle_status_checked(const MotorAuditStatus& status,
                                    std::uint8_t reg02)
{
    // Same decision as idle_status(); on refusal, names the first field
    // that fails, from the status already read.
    if (idle_status(status, reg02)) return true;

    if (status.reg01 != kScanClearControl)
        return refuse("motor status REG01", REG_0x01, kScanClearControl, status.reg01, 0xff, false);
    if (status.reg02 != reg02)
        return refuse("motor status REG02", REG_0x02, reg02, status.reg02, 0xff, false);

    if (status.reg40 & kReg40ActivityBits)
        return refuse("motor status REG40 (motor/scan busy)", REG_0x40, 0x00, status.reg40,
                      kReg40ActivityBits, false);
    if ((status.reg41 & kReg41HomeIdleMask) != kReg41HomeIdle)
        return refuse("motor status REG41 (PWRBIT 80, HOMESNR 08, FEBUSY 02, MOTORENB 01)",
                      REG_0x41, kReg41HomeIdle, status.reg41, kReg41HomeIdleMask, false);

    if (status.valid_words != 0)
        return refuse("motor status VALIDWORD counter (REG42-45)", REG_VALIDWORD, 0,
                      static_cast<int>(status.valid_words), 0, false);
    if (status.feed_steps != 0)
        return refuse("motor status FEED counter (REG48-4A)", REG_FEEDCNT, 0,
                      static_cast<int>(status.feed_steps), 0, false);
    if (status.scan_lines != 0)
        return refuse("motor status LINE counter (REG4B-4D)", REG_SCANCNT, 0,
                      static_cast<int>(status.scan_lines), 0, false);

    return refuse("motor status", -1, -1, -1, 0, false);
}

bool ScanOwner::read_pin_levels(std::uint8_t address)
{
    // Datasheet (GL845 rev. 1.02, p. 53): REG6C/6D read physical GPIO pin
    // levels, not necessarily the last written output latch. A successful
    // read supplies observation only; it does NOT prove the GPIO setup.
    std::uint8_t pins = 0;
    if (!port_.read_register(address, pins))
        return refuse(address == REG_0x6C ? "REG6C GPIO pin levels (read only, not compared)"
                                          : "REG6D GPIO pin levels (read only, not compared)",
                      address, -1, -1, 0xff, true);
    return true;
}

bool ScanOwner::idle_e1()
{
    CheckScope scope(*this, "idle_e1");
    if (!motor_steps_match(RegisterReference::E1) ||
        !matches_all({{REG_0x01, kScanClearControl}, {REG_0x02, kRestedMotorControl},
                      {REG_0x03, kLampOffControl}, {REG_0x04, 0x22},
                      {REG_0x05, e1_value(REG_0x05)}, {REG_0x0B, 0x4a}, {REG_0xA2, 0x0f},
                      RegisterCheck::pins(REG_0x6C), {REG_0x6E, e1_value(REG_0x6E)},
                      {REG_0xAB, 0x00}, {REG_0xAC, 0x00}}))
        return false;

    MotorAuditStatus status{};
    if (!port_.read_motor_status(status))
        return refuse("motor status read", -1, -1, -1, 0, true);
    return idle_status_checked(status, kRestedMotorControl) &&
           matches_all({{REG_0x01, kScanClearControl}, {REG_0x02, kRestedMotorControl}});
}

bool ScanOwner::sensor_matches(RegisterReference reference)
{
    const bool session = reference == RegisterReference::WINDOWS_SESSION;
    CheckScope scope(*this, session ? "sensor_matches(Windows values)" :
                                      "sensor_matches(E1 values)");
    for (std::size_t i = 0; i < session_sensor_address_count(session_profile(area_)); ++i) {
        const auto address = kSessionSensorAddresses[i];
        if (!matches(address, session ? session_value(area_, address) : e1_value(address)))
            return false;
    }

    // The four extra Windows registers must already be zero. E1 does not
    // declare their cold readbacks, so we refuse to initialize them blindly.
    for (const auto address : kAdditionalSessionRegisters)
        if (!matches(address, 0x00)) return false;
    return true;
}


bool ScanOwner::motor_steps_match(RegisterReference reference)
{
    // Datasheet (GL845 rev. 1.02; docs/HARDWARE.md): REG22/23 are
    // FWDSTEP/BWDSTEP motor parameters. They MUST remain at E1 values
    // throughout the pre-motion sensor/timing stage. Their Windows values
    // may only be established by the separate, audit-gated powered owner.
    const bool session = reference == RegisterReference::WINDOWS_SESSION;
    CheckScope scope(*this, session ? "motor_steps_match(Windows values)" :
                                      "motor_steps_match(E1 values)");
    const auto value = [&](std::uint8_t address) {
        return session ? session_value(area_, address) : e1_value(address);
    };
    return matches_all({{REG_FWDSTEP, value(REG_FWDSTEP)}, {REG_BWDSTEP, value(REG_BWDSTEP)}});
}

bool ScanOwner::timing_matches()
{
    CheckScope scope(*this, "timing_matches");
    for (const auto address : kSessionTimingAddresses)
        if (!matches(address, session_value(area_, address))) return false;
    return true;
}

bool ScanOwner::powered_matches()
{
    if (!timing_matches() ||
        !sensor_matches(RegisterReference::WINDOWS_SESSION) ||
        !motor_steps_match(RegisterReference::WINDOWS_SESSION) ||
        !powered_session_registers_match())
        return false;

    MotorAuditStatus status{};
    return port_.read_motor_status(status) && powered_status(status) &&
           matches_all({{REG_0x01, kScanClearControl}, {REG_0x02, kPoweredMotorControl}});
}

bool ScanOwner::powered_session_registers_match()
{
    if (!matches_all({{REG_0x01, kScanClearControl}, {REG_0x02, kPoweredMotorControl},
                      {REG_0x03, kLampOnControl}, {REG_0x04, 0x22},
                      {REG_0x05, e1_value(REG_0x05)}, RegisterCheck::pins(REG_0x6C),
                      {REG_0x6E, session_value(area_, REG_0x6E)},
                      {REG_0xAB, 0x00}, {REG_0xAC, 0x00}}))
        return false;

    // Observed (USB, Windows full-size 600 dpi): the 600-dpi session lowers
    // the motor-driver Vref, REG80=0xFA (300 dpi: E1 0xFF). Verified before
    // the first motion of either profile. REGA6/REGA8 GPIO levels are not
    // compared (pin reads; see verify_profile_readback); only REGA8[6:3].
    if (!matches_all({{REG_0x80, session_value(area_, REG_0x80)}}))
        return false;
    if (area_ == ScanProfile::FULL_PLATEN_1200 &&
        !matches_all({RegisterCheck::pins(REG_0x6D), {REG_0x6F, 0x80}}))
        return false;

    // Observed (USB), REGA8: compare the output controls [6:3], not pin levels [2:0].
    std::uint8_t a8 = 0;
    if (!port_.read_register(REG_0xA8, a8))
        return refuse("REGA8 GPIO direction", REG_0xA8, -1, -1, kRegA8OutputControlBits, true);
    const auto expected_a8 = session_value(area_, REG_0xA8);
    if ((a8 & kRegA8OutputControlBits) != (expected_a8 & kRegA8OutputControlBits))
        return refuse("REGA8 GPIO direction bits", REG_0xA8, expected_a8, a8,
                      kRegA8OutputControlBits, false);
    return true;
}

bool ScanOwner::calibration_controls_match(ScanCalibrationControls controls)
{
    // This guard checks SCAN *clear*, before CalibrationStart enables it.
    // It does not establish motor/sensor safety or a Windows-equivalent
    // write ordering. Test before and after AFE feedback writes; a 1342-pixel
    // stage is not a valid full-area calibration merely because REG01 is idle.
    const CalibrationControlBytes mode = control_bytes(controls);

    if (!matches_all(calibration_stage_checks(controls)) ||
        !matches_all({{REG_0x01, mode.reg01}, {REG_0x02, mode.reg02}, {REG_0x03, mode.reg03},
                      {REG_0x04, 0x62}}) ||
        !motor_steps_match(RegisterReference::E1) ||
        !matches_all({{REG_0x05, 0x40}, {REG_0x06, 0x10}, RegisterCheck::pins(REG_0x6C),
                      {REG_0x6E, session_value(area_, REG_0x6E)},
                      {REG_0xAB, 0x00}, {REG_0xAC, 0x00}})) return false;

    MotorAuditStatus status{};
    if (!port_.read_motor_status(status) ||
        status.reg01 != mode.reg01 || status.reg02 != mode.reg02) return false;

    // No claim that a calibration-stage motor is idle or at HOME.
    return matches_all({{REG_0x01, mode.reg01}, {REG_0x02, mode.reg02},
                        {REG_0x03, mode.reg03}, {REG_0x04, 0x62}});
}

std::vector<ScanOwner::RegisterCheck>
ScanOwner::calibration_stage_checks(ScanCalibrationControls controls) const
{
    std::vector<RegisterCheck> checks;
    const bool speed1 = area_ == ScanProfile::FULL_PLATEN_1200;
    if (speed1) {
        // Observed (USB, full-platen RGB/gray Speed1): stationary and
        // moving calibration retain Speed1 timing and GPIO direction.
        checks = {{REG_0x1C, 0x20}, {REG_0x5A, 0xc0}, RegisterCheck::pins(REG_0x6D), {REG_0x6F, 0x80},
                  {REG_0x80, 0xfa}, {REG_LPERIOD, 0x2a}, {REG_LPERIOD_LOW, 0xf8}};
    }

    if (controls == ScanCalibrationControls::PRELIMINARY || !full_platen(area_)) return checks;
    const bool bright = controls == ScanCalibrationControls::BRIGHT;
    const auto stage = shading_stage_registers(area_);
    const auto window = full_platen_window(area_);
    const auto dpiset = stage_dpiset(area_);
    const std::uint16_t maxwd = speed1 && image_ == MainStartMode::GRAY ?
        kFull1200MonoShadingMaxwd : stage.maxwd;
    const RegisterCheck stage_window[] = {
        {REG_0x1E, stage.wdtime_linesel},
        {REG_BUFSEL, bright ? stage.bufsel_bright : stage.bufsel_dark},
        {REG_STRPIXEL, high_byte(window.start_pixel)},
        {REG_STRPIXEL_LOW, low_byte(window.start_pixel)},
        {REG_ENDPIXEL, high_byte(window.end_pixel)},
        {REG_ENDPIXEL_LOW, low_byte(window.end_pixel)},
        {REG_DPISET, high_byte(dpiset)},
        {REG_DPISET_LOW, low_byte(dpiset)},
        {REG_MAXWD_MID, high_byte(maxwd)},
        {REG_MAXWD_LOW, low_byte(maxwd)},
    };
    checks.insert(checks.end(), std::begin(stage_window), std::end(stage_window));

    // Speed1 keeps its bright STEPNO through the dark stage as well.
    if (bright || speed1) checks.push_back({REG_STEPNO, stage.stepno});
    if (bright) checks.push_back({REG_FASTNO, stage.stepno});

    // Observed (USB, full-size 600 dpi): the bright stage runs at LPERIOD 0x157C.
    if (bright && area_ == ScanProfile::FULL_PLATEN_600) {
        checks.push_back({REG_LPERIOD, 0x15});
        checks.push_back({REG_LPERIOD_LOW, 0x7c});
    }

    return checks;
}

bool ScanOwner::at_calibration_idle()
{
    // Observed (USB, same capture): after the 2200-step feed REG41 reads
    // F4: powered, away from HOME, motor inactive. FEEDFSH is recorded by
    // the port but deliberately not required here.
    MotorAuditStatus status{};
    if (!port_.read_motor_status(status) || status.reg01 != kScanClearControl ||
        status.reg02 != kCalibrationFeedMotorControl || !idle_away_from_home(status))
        return false;

    // Recheck the controls and session-specific motion/GPIO configuration.
    return matches_all({{REG_0x01, kScanClearControl}, {REG_0x02, kCalibrationFeedMotorControl}}) &&
           motor_steps_match(RegisterReference::WINDOWS_SESSION) &&
           matches_all({{REG_0x6E, session_value(area_, REG_0x6E)},
                        {REG_0xAB, 0x00}, {REG_0xAC, 0x00}});
}

bool ScanOwner::write_feedback(
    const std::vector<AfeReferenceWord>& words,
    ScanCalibrationControls controls)
{
    // Observed (USB, RGB 300 dpi; docs/HARDWARE.md): 41 completed AFE
    // writes precede the main start, including the eight initial words
    // owned by ScanSetup. The remaining 33 bound this whole session.
    constexpr unsigned kMaxFeedbackWrites = kMaxSessionAfeWrites - kInitialAfeWordCount;
    if (words.size() > kMaxFeedbackWrites - feedback_writes_) return false;

    // Validate the whole proposal before the first write: an invalid
    // late entry must not leave a partially applied batch.
    for (const auto& word : words) {
        if (word.address < kAfeGainFirst || word.address >= kAfeRegisterCount ||
            word.value > kMaxAfeWord)
            return false;
        if (word.address < kAfeOffsetFirst && word.value > kMaxPgaCode)
            return false;
    }

    // The selector has no USB capability, but also reject any unexpected
    // control-state change across its invocation.
    if (!calibration_controls_match(controls)) return false;
    for (const auto& word : words) {
        AfeUsbWriter writer(port_);
        write_attempted_ = true;
        if (!writer.write(word.address, word.value)) return false;
        ++feedback_writes_;
    }

    // These allowlisted AFE triplets do not address motor/SCAN registers.
    // Each write remains acknowledged; check the controls once after the
    // complete feedback group, before any subsequent stage or trigger.
    // No analog readback is assumed (the indirect AFE reads returned zero).
    return calibration_controls_match(controls);
}

bool ScanOwner::prepare_preliminary(unsigned step,
                                                      std::uint32_t width)
{
    if (phase_ != ScanOwnerPhase::POWERED_READY ||
        step >= kPreliminaryLineCount ||
        step != next_preliminary_ || preliminary_pending_ ||
        width != preliminary_width(area_, step) ||
        (step == 0 ? calibration_progress_ != CalibrationProgress::NONE :
                     calibration_progress_ != CalibrationProgress::PRELIMINARY)) {
        phase_ = ScanOwnerPhase::FAILED;
        return false;
    }

    phase_ = ScanOwnerPhase::FAILED;
    try {
        if (setup_.phase() != ScanSetupPhase::AFE_INITIALIZED) return false;
        const auto controls = ScanCalibrationControls::PRELIMINARY;
        if (step == 0) {
            // First motor command of the session: only from the verified
            // powered state, still reported at HOME with zero counters.
            if (!powered_matches()) return false;
            write_attempted_ = true;
            if (!port_.feed_to_calibration_position() || !at_calibration_idle())
                return false;
            if (!port_.enter_calibration_controls(controls) ||
                !calibration_controls_match(controls)) return false;
            std::vector<AfeReferenceWord> words;
            if (!feedback_.select_initial_words(words) ||
                !write_feedback(words, controls)) return false;
        }

        if (!calibration_controls_match(controls)) return false;
        write_attempted_ = true;
        if (!port_.prepare_calibration_line(step) ||
            !calibration_controls_match(controls)) return false;
        preliminary_pending_ = true;
        calibration_progress_ = CalibrationProgress::PRELIMINARY;
        phase_ = ScanOwnerPhase::POWERED_READY;
        return true;
    } catch (...) { return refuse_exception(OPTICBOOK4800_SITE); }
}

bool ScanOwner::finish_preliminary(
    unsigned step, const std::vector<std::uint8_t>& raw)
{
    if (phase_ != ScanOwnerPhase::POWERED_READY ||
        calibration_progress_ != CalibrationProgress::PRELIMINARY ||
        !preliminary_pending_ || step != next_preliminary_ ||
        step >= kPreliminaryLineCount ||
        raw.size() != static_cast<std::size_t>(
            preliminary_width(area_, step)) * kCalibrationBytesPerPixel) {
        phase_ = ScanOwnerPhase::FAILED;
        return false;
    }

    phase_ = ScanOwnerPhase::FAILED;
    try {
        // Calibration has cleared REG01.SCAN after receiving
        // this exact line. No extra SCAN-clear or REG0F occurs here.
        const auto controls = ScanCalibrationControls::PRELIMINARY;
        if (!calibration_controls_match(controls)) return false;
        std::vector<AfeReferenceWord> words;
        if (!feedback_.select_feedback_words(step, raw, words) ||
            !write_feedback(words, controls)) return false;
        preliminary_pending_ = false;
        ++next_preliminary_;
        phase_ = ScanOwnerPhase::POWERED_READY;
        return true;
    } catch (...) { return refuse_exception(OPTICBOOK4800_SITE); }
}

bool ScanOwner::prepare_dark(std::uint32_t width)
{
    if (phase_ != ScanOwnerPhase::POWERED_READY || width != profile_rgb_frame(area_).width_pixels ||
        calibration_progress_ != CalibrationProgress::PRELIMINARY ||
        preliminary_pending_ || next_preliminary_ != kPreliminaryLineCount) {
        phase_ = ScanOwnerPhase::FAILED;
        return false;
    }

    phase_ = ScanOwnerPhase::FAILED;
    try {
        if (!calibration_controls_match(ScanCalibrationControls::PRELIMINARY))
            return false;
        write_attempted_ = true;
        const auto controls = ScanCalibrationControls::DARK;
        if (!port_.enter_calibration_controls(controls) ||
            !calibration_controls_match(controls)) return false;
        std::vector<AfeReferenceWord> words;
        if (!feedback_.select_dark_words(words) ||
            !write_feedback(words, controls)) return false;
        calibration_progress_ = CalibrationProgress::DARK;
        phase_ = ScanOwnerPhase::POWERED_READY;
        return true;
    } catch (...) { return refuse_exception(OPTICBOOK4800_SITE); }
}

bool ScanOwner::prepare_bright(std::uint32_t width)
{
    if (phase_ != ScanOwnerPhase::POWERED_READY || width != profile_rgb_frame(area_).width_pixels ||
        calibration_progress_ != CalibrationProgress::DARK) {
        phase_ = ScanOwnerPhase::FAILED;
        return false;
    }

    phase_ = ScanOwnerPhase::FAILED;
    try {
        // The workflow, not the owner, must have acquired all 32 dark rows,
        // cleared SCAN and uploaded dark shading before reaching this call.
        // This guard cannot independently verify those completed transfers.
        std::vector<AfeReferenceWord> words;
        if (!feedback_.select_bright_words(words) ||
            !write_feedback(words, ScanCalibrationControls::DARK))
            return false;
        write_attempted_ = true;

        // Motor-active from here: the bright control state powers the
        // phases and its 48-line read moves the carriage forward.
        if (!port_.enter_calibration_controls(ScanCalibrationControls::BRIGHT) ||
            !calibration_controls_match(ScanCalibrationControls::BRIGHT))
            return false;
        calibration_progress_ = CalibrationProgress::BRIGHT;
        phase_ = ScanOwnerPhase::POWERED_READY;
        return true;
    } catch (...) { return refuse_exception(OPTICBOOK4800_SITE); }
}

bool ScanOwner::verify_or_prepare_idle_e1()
{
    if (!active()) return false;
    CheckScope scope(*this, "verify_or_prepare_idle_e1");
    if (phase_ != ScanOwnerPhase::NEW) {
        phase_ = ScanOwnerPhase::FAILED;
        return refuse("owner phase is not NEW (single use)", -1, -1, -1, 0, false);
    }

    phase_ = ScanOwnerPhase::FAILED;
    try {
        if (!idle_e1() || !sensor_matches(RegisterReference::E1)) return false;

        // The caller stages the nine timing registers through ScanSetup.
        phase_ = ScanOwnerPhase::E1_VERIFIED;
        return active();
    } catch (...) {
        return refuse_exception(OPTICBOOK4800_SITE,
                                "software exception during the checks");
    }
}

bool ScanOwner::configure_sensor_afe_buffers()
{
    CheckScope scope(*this, "configure_sensor_afe_buffers");
    if (phase_ != ScanOwnerPhase::E1_VERIFIED)
        return refuse("owner phase is not E1_VERIFIED", -1, -1, -1, 0, false);
    phase_ = ScanOwnerPhase::FAILED;
    try {
        if (setup_.phase() != ScanSetupPhase::TIMING_READY)
            return refuse("timing setup phase is not TIMING_READY", -1, -1, -1, 0, false);
        if (!idle_e1() || !timing_matches() || !sensor_matches(RegisterReference::E1)) return false;

        // All source values come from the E1 profile and the captured RGB
        // session reference; only the 12 hard-allowlisted sensor addresses
        // may appear. No arbitrary register block can enter this port.
        std::array<std::uint8_t, kSessionSensorAddresses.size() * 2> pairs{};
        unsigned length = 0;
        for (std::size_t i = 0; i < session_sensor_address_count(session_profile(area_)); ++i) {
            const auto address = kSessionSensorAddresses[i];
            const auto target = session_value(area_, address);
            if (target == e1_value(address)) continue;
            pairs[length++] = address;
            pairs[length++] = target;
        }

        if (length != 0) {
            write_attempted_ = true;
            if (port_.write_sensor_pairs(pairs.data(), length) !=
                static_cast<int>(length))
                return refuse("sensor register write", -1, -1, -1, 0, true);
        }

        if (!sensor_matches(RegisterReference::WINDOWS_SESSION) || !timing_matches() ||
            !motor_steps_match(RegisterReference::E1) || !idle_e1()) return false;
        phase_ = ScanOwnerPhase::SENSOR_READY;
        return true;
    } catch (...) {
        return refuse_exception(OPTICBOOK4800_SITE,
                                "software exception during the checks");
    }
}

bool ScanOwner::prepare_powered_calibration_session()
{
    if (phase_ != ScanOwnerPhase::SENSOR_READY) return false;

    // ScanPipeline has already latched RECOVERY_REQUIRED before calling
    // this method. No powered transition is attempted on an invalid state.
    phase_ = ScanOwnerPhase::FAILED;
    try {
        if (setup_.phase() != ScanSetupPhase::TIMING_READY ||
            !idle_e1() || !timing_matches() || !sensor_matches(RegisterReference::WINDOWS_SESSION) ||
            !motor_steps_match(RegisterReference::E1)) return false;
        // The port sends only the five remaining session values; the
        // 107-pair Windows block is never replayed.
        write_attempted_ = true;
        if (!port_.enter_powered_calibration_session() || !powered_matches())
            return false;
        phase_ = ScanOwnerPhase::POWERED_READY;
        return true;
    } catch (...) { return refuse_exception(OPTICBOOK4800_SITE); }
}

bool ScanOwner::motor_sensitive_main_fields_match(MainStaging staging)
{
    // Software policy: preserve motor/Vref and GPIO direction bytes.
    // REG6C is a read of pin levels, not evidence that its output latch
    // equals the captured Windows write value. Pin stability is checked
    // separately around main-image staging, not equated with latch state.
    constexpr std::array<std::uint8_t, 9> kSensitive{{
        REG_STEPNO, REG_FWDSTEP, REG_BWDSTEP, REG_0x6A, REG_0x6B, REG_0x6C, REG_0x6E, REG_0x80,
        REG_0x02
    }};

    // Before main staging, a freshly calibrated full-platen positioning feed
    // leaves its own fast-feed count in REG6A instead of the main value.
    const bool positioning_feed_programmed =
        !cached_ && full_platen(area_) && staging == MainStaging::NOT_STAGED;
    const auto positioning_reg6a = motor_feed_reg6a(plan_.position_steps);

    for (const auto address : kSensitive) {
        std::uint8_t planned = 0;
        if (!find_register_value(plan_.common, address, planned))
            return false;

        if (address == REG_0x6C) {
            if (!read_pin_levels(REG_0x6C)) return false;
            continue;
        }

        const bool positioning_value = address == REG_0x6A && positioning_feed_programmed;
        if (!matches(address, positioning_value ? positioning_reg6a : planned))
            return false;
    }

    return true;
}

bool ScanOwner::positioned_idle()
{
    MotorAuditStatus status{};

    // Observed (USB, RGB 300 dpi; docs/HARDWARE.md): REG40/41 before
    // main start report a non-HOME motor-inactive stage. The REG02=0x30
    // check is software policy: motor-related changes are forbidden during
    // the later, nominally non-moving main-image preparation callback.
    return port_.read_motor_status(status) &&
           motor_audit_ready_before_main(status) &&
           status.reg01 == kScanClearControl && status.reg02 == kMainMotorControl &&
           matches_all({{REG_0x01, kScanClearControl}, {REG_0x02, kMainMotorControl},
                        RegisterCheck::pins(REG_0x6C),
                        {REG_0x6E, session_value(area_, REG_0x6E)}});
}

bool ScanOwner::observed_main_ready()
{
    ScanRegisterObserver observer(port_);
    MainStartSnapshot snapshot;
    return observer.read_main_ready_snapshot(plan_, snapshot) &&
           compare_main_ready(snapshot, plan_).matches();
}

bool ScanOwner::observed_main_started()
{
    ScanRegisterObserver observer(port_);
    MainStartSnapshot snapshot;

    // Post-REG0F configuration bytes are non-atomic and may change while
    // the scan runs. USB read errors still fail; a value difference alone
    // must not strand an active scan. The pipeline logs the discrepancy
    // and uses the strictly verified pre-start geometry for image I/O.
    return observer.read_main_start_snapshot(plan_, snapshot);
}

bool ScanOwner::position_after_calibration()
{
    if (phase_ != ScanOwnerPhase::POWERED_READY ||
        setup_.phase() != ScanSetupPhase::AFE_INITIALIZED ||
        calibration_progress_ != CalibrationProgress::BRIGHT ||
        preliminary_pending_ || next_preliminary_ != kPreliminaryLineCount) {
        phase_ = ScanOwnerPhase::FAILED;
        return false;
    }

    phase_ = ScanOwnerPhase::FAILED;
    try {
        // The composing Calibration must already be COMPLETE:
        // the owner cannot infer completion of bright shading merely from
        // its earlier prepare_bright() callback. calibrate_and_position enforces
        // this order, including seven starts and both shading uploads.
        if (!calibration_controls_match(ScanCalibrationControls::BRIGHT))
            return false;
        // Motor-active: one bounded forward feed, then REG02=0x30.
        write_attempted_ = true;
        if (!port_.position_calibrated_head() || !positioned_idle() ||
            !motor_sensitive_main_fields_match(MainStaging::NOT_STAGED)) return false;
        phase_ = ScanOwnerPhase::POSITIONED;
        return true;
    } catch (...) { return refuse_exception(OPTICBOOK4800_SITE); }
}

bool ScanOwner::prepare_main_image()
{
    if (phase_ != ScanOwnerPhase::POSITIONED) {
        phase_ = ScanOwnerPhase::FAILED;
        return false;
    }

    phase_ = ScanOwnerPhase::FAILED;
    try {
        std::uint8_t pins_before = 0;
        if (!positioned_idle() || !motor_sensitive_main_fields_match(MainStaging::NOT_STAGED) ||
            !port_.read_register(gl845::REG_0x6C, pins_before)) return false;
        // The port stage writes no REG02, REG01.SCAN, REG0F or motor
        // table. The complete captured snapshot is verified afterwards.
        write_attempted_ = true;
        std::uint8_t pins_after = 0;
        if (!port_.stage_main_image_registers() || !positioned_idle() ||
            !motor_sensitive_main_fields_match(MainStaging::STAGED) ||
            !port_.read_register(gl845::REG_0x6C, pins_after) || pins_after != pins_before ||
            !observed_main_ready()) return false;
        phase_ = ScanOwnerPhase::MAIN_READY;
        return true;
    } catch (...) { return refuse_exception(OPTICBOOK4800_SITE); }
}

bool ScanOwner::start_main_image()
{
    if (phase_ != ScanOwnerPhase::MAIN_READY) {
        phase_ = ScanOwnerPhase::FAILED;
        return false;
    }

    phase_ = ScanOwnerPhase::FAILED;
    try {
        if (!positioned_idle() || !motor_sensitive_main_fields_match(MainStaging::STAGED) ||
            !observed_main_ready()) return false;
        write_attempted_ = true;
        if (!port_.trigger_main_image() || !observed_main_started()) return false;
        phase_ = ScanOwnerPhase::MAIN_STARTED;
        return true;
    } catch (...) { return refuse_exception(OPTICBOOK4800_SITE); }
}

bool ScanOwner::finish_main_image()
{
    if (!active()) return false;
    if (phase_ != ScanOwnerPhase::MAIN_STARTED) {
        phase_ = ScanOwnerPhase::FAILED;
        return false;
    }

    phase_ = ScanOwnerPhase::FAILED;
    try {
        // Observed (USB, RGB 300 dpi): Windows first observes SCANFSH=1,
        // then clears SCAN with the return still active (REG02.AGOHOME).
        // The port waits for this flag before any end-of-scan write; HOME
        // is subsequently only observed, never commanded by the host.
        write_attempted_ = true;
        if (!port_.clear_main_scan_enable()) return false;
        phase_ = ScanOwnerPhase::IMAGE_COMPLETE;
        return true;
    } catch (...) { return refuse_exception(OPTICBOOK4800_SITE); }
}

bool ScanOwner::confirm_home_idle_and_rest()
{
    if (!active()) return false;
    if (phase_ != ScanOwnerPhase::IMAGE_COMPLETE) {
        phase_ = ScanOwnerPhase::FAILED;
        return false;
    }

    phase_ = ScanOwnerPhase::FAILED;
    try {
        if (!port_.await_passive_home_idle()) return false;

        MotorAuditStatus first{}, second{};
        if (!port_.read_motor_status(first) || !port_.read_motor_status(second))
            return false;
        const auto home_idle = [](const MotorAuditStatus& s) {
            const auto observed = s.controller();
            return !s.scan_enabled() && !observed.activity_reported() &&
                   observed.power_reported() && observed.home_reported() && !observed.frontend_busy();
        };
        if (!home_idle(first) || !home_idle(second))
            return false;

        // Two HOME observations must agree; then check both control bytes again.
        if (first.reg01 != second.reg01 || first.reg02 != second.reg02 ||
            first.reg40 != second.reg40 || first.reg41 != second.reg41)
            return false;
        if (!matches_all({{REG_0x01, first.reg01}, {REG_0x02, first.reg02}}))
            return false;

        // Software policy: phase power is removed only after HOME and
        // motor idle were confirmed above; otherwise nothing is written.
        MotorAuditStatus rest{};
        if (!port_.rest_after_home() || !matches(REG_0x02, kRestedMotorControl) ||
            !port_.read_motor_status(rest) || !home_idle(rest))
            return false;
        phase_ = ScanOwnerPhase::HOME_CONFIRMED;
        return active();
    } catch (...) { return refuse_exception(OPTICBOOK4800_SITE); }
}

bool ScanOwner::supports_mode(MainStartMode mode) const noexcept
{
    // The owner and the port are built for one image mode; never mix them.
    return mode == image_ &&
           (mode == MainStartMode::RGB || mode == MainStartMode::GRAY);
}

bool ScanOwner::active() const noexcept
{
    return phase_ != ScanOwnerPhase::FAILED;
}

bool ScanOwner::accept(bool success) noexcept
{
    if (!success) phase_ = ScanOwnerPhase::FAILED;
    return success && active();
}

bool ScanOwner::configure_sensor_afe_buffers(MainStartMode mode)
{
    if (!supports_mode(mode) || !active() || !accept(setup_.prepare_timing()))
        return false;
    return active() && accept(configure_sensor_afe_buffers());
}

bool ScanOwner::read_motor_audit_status(MotorAuditStatus& status)
{
    status = {};
    return active() && accept(observer_.read_motor_audit_status(status));
}

bool ScanOwner::calibrate_and_position(MainStartMode mode)
{
    if (!supports_mode(mode) || !active() || calibration_.phase() != CalibrationPhase::NEW) return false;

    // Never position after a partial calibration or a USB ambiguity.
    // The full captured session includes REG02=0x78 (motor power/HOME).
    // Never enter that state in CONFIGURE_SENSOR, before the motion audit.
    if (!accept(prepare_powered_calibration_session())) return false;

    // Only the injected owner can establish the motor-active pre-AFE state;
    // ScanSetup then verifies it before emitting the eight captured words.
    if (!active() || !accept(setup_.initialize_afe())) return false;
    if (cached_) {
        // Observed (USB, successive full-platen scans): no calibration
        // reads; one direct feed from the newly referenced HOME. Restore
        // host-owned AFE/shading rather than assuming RAM and the analog
        // state survived a released USB handle and the E1 reapplication.
        if (!accept(port_.restore_calibration(*cached_)) ||
            !accept(port_.position_calibrated_head()) || !positioned_idle() ||
            !motor_sensitive_main_fields_match(MainStaging::NOT_STAGED)) return accept(false);
        phase_ = ScanOwnerPhase::POSITIONED;
        return true;
    }

    if (!active() || !accept(calibration_.run())) return false;
    return active() && accept(position_after_calibration());
}

bool ScanOwner::prepare_main_image(MainStartMode mode)
{
    return supports_mode(mode) && active() &&
           (cached_ || calibration_.phase() == CalibrationPhase::COMPLETE) &&
           accept(prepare_main_image());
}

bool ScanOwner::read_main_ready_snapshot(MainStartSnapshot& snapshot)
{
    snapshot = MainStartSnapshot{};
    return active() && accept(observer_.read_main_ready_snapshot(plan_, snapshot));
}

bool ScanOwner::start_main_image(MainStartMode mode)
{
    return supports_mode(mode) && active() &&
           (cached_ || calibration_.phase() == CalibrationPhase::COMPLETE) &&
           accept(start_main_image());
}

bool ScanOwner::read_main_start_snapshot(MainStartSnapshot& snapshot)
{
    snapshot = MainStartSnapshot{};
    return active() && accept(observer_.read_main_start_snapshot(plan_, snapshot));
}

} // namespace opticbook4800
