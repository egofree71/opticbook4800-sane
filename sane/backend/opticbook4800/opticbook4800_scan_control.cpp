// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/**
 * @file
 * @brief Fixed profile configuration, motor and acquisition control stages.
 *
 * These are methods of the same BoundedScanUsbPort: one mutex, stage state,
 * journal and failure latch. No second owner or transport is introduced.
 */
#include "opticbook4800_log.h"
#include "opticbook4800_afe_gain.h"
#include "opticbook4800_registers.h"
#include "opticbook4800_usb_protocol.h"
#include "opticbook4800_scan_usb_port.h"
#include "opticbook4800_build_gates.h"
#include "opticbook4800_motor_tables.h"
#include "opticbook4800_scan_observer.h"
#include "opticbook4800_scan_session_reference.h"
#include "opticbook4800_e1_profile.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <initializer_list>
#include <stdexcept>

namespace opticbook4800 {
namespace {
// Fail closed if a future edit changes a base stage or duplicates a register.
void apply_changes(std::vector<StagePair>& batch,
                   StageChanges changes)
{
    for (const auto& change : changes) {
        unsigned found = 0;
        for (auto& pair : batch) {
            if (pair.address == change.address) {
                if (pair.value != change.previous)
                    throw std::invalid_argument("Stage profile changed unexpectedly");
                pair.value = change.value;
                ++found;
            }
        }

        if (found != 1) throw std::invalid_argument("Stage override not unique");
    }
}

// Observed (USB, full-platen 1200 dpi gray): change only MAXWD's lower
// two bytes. The calibration geometry, RGB16 transport and BUFSEL stay
// identical to the color request; the existing batch remains authoritative.
void replace_calibration_maxwd(std::vector<StagePair>& batch, std::uint16_t rgb,
                               std::uint16_t mono)
{
    using gl845::high_byte;
    using gl845::low_byte;
    apply_changes(batch, {
        {gl845::REG_MAXWD_MID, high_byte(rgb), high_byte(mono)},
        {gl845::REG_MAXWD_LOW, low_byte(rgb), low_byte(mono)}
    });
}

// Observed (USB, full-platen 1200 dpi RGB): the programmed RGB calibration
// MAXWD values that the gray request replaces (narrow preliminary line,
// wide preliminary line, dark and bright stages).
constexpr std::uint16_t kPreliminaryNarrowRgbMaxwd = 0x0ae3;
constexpr std::uint16_t kFull1200WideRgbMaxwd = 0x1488;
constexpr std::uint16_t kFull1200ShadingRgbMaxwd = 0x1459;

/** A fixed captured batch selected by profile. */
struct StageBatch {
    const StagePair* pairs;
    std::size_t count;
};

/** The powered-session batch of the area's sensor speed. */
StageBatch powered_session_batch(ScanProfile area)
{
    switch (session_profile(area)) {
        case SessionProfile::DPI1200:
            return {kPoweredSession1200Batch.data(), kPoweredSession1200Batch.size()};
        case SessionProfile::DPI600:
            return {kPoweredSession600Batch.data(), kPoweredSession600Batch.size()};
        case SessionProfile::DPI300: break;
    }

    return {kPoweredSessionBatch.data(), kPoweredSessionBatch.size()};
}

/** Line period of the two-entry stationary motor table, by sensor speed. */
std::uint16_t stationary_table_period(ScanProfile area)
{
    switch (session_profile(area)) {
        case SessionProfile::DPI1200: return kStationaryTablePeriod1200;
        case SessionProfile::DPI600: return kStationaryTablePeriod600;
        case SessionProfile::DPI300: break;
    }

    return kStationaryTablePeriod;
}

// Keep allocation at the original stage boundary. Apply the static groups
// in order, checking each old value independently of the write.
template <std::size_t N>
std::vector<StagePair> profile_batch(const std::array<StagePair, N>& base,
                                    ScanProfile area,
                                    const StageProfileOverrides& overrides)
{
    std::vector<StagePair> result(base.begin(), base.end());
    StageChangeGroups groups;
    switch (area) {
        case ScanProfile::CAPTURED_CROP: return result;
        case ScanProfile::FULL_PLATEN_300: groups = overrides.full300; break;
        case ScanProfile::FULL_PLATEN_150: groups = overrides.full150; break;
        case ScanProfile::FULL_PLATEN_600: groups = overrides.full600; break;
        case ScanProfile::FULL_PLATEN_100: groups = overrides.full100; break;
        case ScanProfile::FULL_PLATEN_1200: groups = overrides.full1200; break;
        default: throw std::invalid_argument("Unknown RGB scan profile");
    }

    for (const auto& changes : groups)
        apply_changes(result, changes);
    return result;
}

// W1a/W1b (USB, 300 RGB): up to 2.284 s until motor inactive.
// Extrapolated full-envelope direct feed is about 2.5 s; retain the 4 s budget.
constexpr unsigned kFeedPolls = 400;        // x 10 ms: at most ~4 s
constexpr unsigned kFeedPollMs = 10;

// Software policy: Windows reads SCANFSH set before clearing SCAN after
// its final RGB bulk IN. Poll only; never clear or retry on timeout.
constexpr unsigned kMainScanFinishPolls = 100; // up to ~1 s
constexpr unsigned kMainScanFinishPollMs = 10;

// Observed (USB, seven Windows cancellations; HARDWARE.md): reproduce the
// measured tail-to-8D and SCAN-clear-ack-to-core intervals, not silicon minima.
constexpr unsigned kCancelTailToCoreMs = 15;
constexpr unsigned kCancelClearToCoreMs = 3;

// Derived (binary analysis): Windows polls index 0x18 while bits 2/3
// are set. Linux keeps its bounded, paced wait and exact USB count checks.
constexpr std::uint8_t kCancelCoreBusyMask = 0x0c;
constexpr std::uint8_t kObservedCancelCoreCompletion = 0x12; // All seven USB traces.

// Software policy: bound cancellation core observations and each USB request.
constexpr unsigned kCancelCorePolls = 16;
constexpr unsigned kCancelCorePollMs = 15;
constexpr unsigned kCancelControlTimeoutMs = 500;
constexpr unsigned kCancelBulkTimeoutMs = 2000;

// Observed (USB): little-endian AHB address 0x01000000 and byte count 4,
// at index 0 (gamma RAM, not the main-image descriptor).
constexpr std::uint8_t kCancelCleanupReadBytes = 4;
constexpr std::array<std::uint8_t, kAhbDescriptorBytes> kCancelCleanupDescriptor{{
    0, 0, 0, 1, kCancelCleanupReadBytes, 0, 0, 0
}};

// Observed (USB, cancellation): core OUT closes the outstanding AHB read.
constexpr std::uint16_t kCloseAhbRequest = 0x008d;

constexpr unsigned kLampOffSettleMs = 300;  // Observed gap before dark.
constexpr unsigned kBrightClearDelayMs = 100;    // Observed gap, bright.

// Observed (USB, three Windows 300-dpi captures; docs/HARDWARE.md): the lamp
// is switched on at session start, before LockPosition, and is never waited
// for. Brief clears (1 ms) are not compensated, and the white reference is
// started 46 ms after relighting a lamp left dark about 0.43 s. This path
// has far fewer transfers in between, so both lead times are explicit. The
// calibration lead (BoundedScanUsbPort::kLampWarmupMs) counts LockPosition
// and actual relight time. Remaining waits are in pauses of at most
// kLampWarmupPauseMs, before the preliminary read or cached main trigger.
constexpr unsigned kLampWarmupPauseMs = 300;
constexpr unsigned kLampRelightMs = 50;

// Observed: 2 feeds + 7 calibration starts + 1 main start.
constexpr unsigned kMaxMoves = 10;

// Observed (USB, standard calibration/main sequence): complete REG01
// control bytes, not just the SCAN bit. Keep the captured stage tables
// and snapshot comparisons independent of these operational values.
constexpr std::uint8_t kMainScanClearControl = 0x22;
constexpr std::uint8_t kMainScanEnableControl = 0x23;
constexpr std::uint8_t kStationaryScanClearControl = 0x02;
constexpr std::uint8_t kStationaryScanEnableControl = 0x03;
// Observed (USB): REG02 at powered session, main acquisition/return, and
// idle E1. A full byte is required (not any motor-power bit combination).
constexpr std::uint8_t kPoweredSessionMotorControl = 0x78;
constexpr std::uint8_t kMainMotorControl = 0x30;
constexpr std::uint8_t kRestedMotorControl = 0x48;

// Observed (USB, four successive full-platen Windows pages): after the
// eight initial AFE words, restore the previous offsets, then gains.
constexpr std::array<std::uint8_t, 6> kCachedAfeOrder{{5, 6, 7, 2, 3, 4}};
static_assert(kInitialAfeWordCount + kCachedAfeOrder.size() == kCachedAfeWordCount,
              "Cached AFE budget must include all restored channel words");

// Observed (USB; HARDWARE.md): three ASIC address/value pairs encode one
// nine-bit external AFE word. Call only after checking pointer and length.
constexpr unsigned kAfeBatchBytes = 6;
bool afe_command_valid(const std::uint8_t* pairs)
{
    return pairs[0] == gl845::REG_0x51 && pairs[1] < kAfeRegisterCount &&
           pairs[2] == gl845::REG_0x3A && pairs[3] <= 1 &&
           pairs[4] == gl845::REG_0x3B;
}

const SessionEvent kCalibrationStartEvents[7] = {
    SessionEvent::CAL_LINE_1_SENT, SessionEvent::CAL_LINE_2_SENT, SessionEvent::CAL_LINE_3_SENT,
    SessionEvent::CAL_LINE_4_SENT, SessionEvent::CAL_LINE_5_SENT, SessionEvent::CAL_DARK_SENT,
    SessionEvent::CAL_BRIGHT_SENT
};

/** The Windows session reference of the area's sensor speed. */
const std::array<SessionRegisterPair, 107>& session_for(ScanProfile area)
{
    return windows_session_reference(session_profile(area));
}

bool equals_expected(const std::uint8_t* pairs, unsigned length,
                     const std::uint8_t* addresses, std::size_t count, ScanProfile area)
{
    if (!pairs || length != 2 * count) return false;
    const auto& session = session_for(area);
    for (std::size_t i = 0; i < count; ++i) {
        if (pairs[i * 2] != addresses[i]) return false;
        bool found = false;
        for (const auto& entry : session) {
            if (entry.address == addresses[i] && entry.value == pairs[i * 2 + 1]) {
                found = true;
                break;
            }
        }

        if (!found) return false;
    }

    return true;
}

} // namespace

bool BoundedScanUsbPort::upload_scan_curve_unlocked(std::uint16_t slow_limit)
{
    // Observed (USB): slots 0 and 1 take 1024 entries, slot 2 the first 256.
    const auto curve = motor_curve(MotorCurveKind::SLOW, slow_limit);
    const auto full = motor_curve_bytes(curve, kMotorTableWords);
    const auto head = motor_curve_bytes(curve, kMotorPrefixWords);
    return upload_unlocked(kMotorSlotAddresses[0], kMotorTableBytes, full) &&
           upload_unlocked(kMotorSlotAddresses[1], kMotorTableBytes, full) &&
           upload_unlocked(kMotorSlotAddresses[2], kMotorPrefixBytes, head);
}

bool BoundedScanUsbPort::upload_feed_curve_unlocked()
{
    // Observed (USB): the session feeds and the automatic return use the
    // fast curve in slots 3 and 4, together with the session GPIO latch.
    // The slower LockPosition curve belongs to the E1 latch and is not
    // mixed with this session.
    const auto bytes = motor_curve_bytes(motor_curve(MotorCurveKind::RETURN), kMotorTableWords);
    return upload_unlocked(kMotorSlotAddresses[3], kMotorTableBytes, bytes) &&
           upload_unlocked(kMotorSlotAddresses[4], kMotorTableBytes, bytes);
}

bool BoundedScanUsbPort::upload_stationary_tables_unlocked()
{
    // Observed (USB): four logical bytes (two little-endian line-period
    // entries) in a zero-padded 512-byte bulk transfer for each scan slot.
    constexpr std::uint32_t kStationaryTableBytes = 4;
    constexpr std::size_t kStationaryTableBulkBytes = 512;
    constexpr unsigned kScanCurveSlots = 3;

    std::vector<std::uint8_t> bulk(kStationaryTableBulkBytes, 0);
    const std::uint16_t period = stationary_table_period(area_);
    bulk[0] = bulk[2] = gl845::low_byte(period);
    bulk[1] = bulk[3] = gl845::high_byte(period);

    for (unsigned slot = 0; slot < kScanCurveSlots; ++slot)
        if (!upload_unlocked(kMotorSlotAddresses[slot], kStationaryTableBytes, bulk)) return false;
    return true;
}

bool BoundedScanUsbPort::write_memory_layout_unlocked(bool gray_layout)
{
    static_assert(kGrayMemoryLayoutPairs.size() == kMemoryLayoutPairs.size(),
                  "Both layouts use the sixteen captured transfers");
    // Select the canonical table here rather than comparing the addresses
    // of header-local constexpr arrays across translation units.
    const auto* pairs = gray_layout ? kGrayMemoryLayoutPairs.data() : kMemoryLayoutPairs.data();
    std::size_t cursor = 0;
    for (const auto count : kMemoryLayoutTransferPairs) {
        if (!write_batch_unlocked(pairs + cursor, count))
            return false;
        cursor += count;
    }

    return cursor == kMemoryLayoutPairs.size() || deny_unlocked();
}

bool BoundedScanUsbPort::counters_clear_unlocked()
{
    // Datasheet (GL845 rev. 1.02, p. 30): SCANCNT must be cleared before
    // each scan; FEDCNT and SCANCNT read zero once REG0D has taken effect.
    for (std::uint8_t address = gl845::REG_FEEDCNT; address <= gl845::REG_SCANCNT_LAST; ++address) {
        std::uint8_t value = 0;
        if (!read_unlocked(address, value)) return false;
        if (value != 0) return deny_unlocked();
    }

    return true;
}

bool BoundedScanUsbPort::stable_idle_unlocked(Carriage carriage, Settle settle)
{
    const bool home = carriage == Carriage::AT_HOME;
    try {
        // Settle after actual motion, not every non-moving register/table
        // transition. A fresh status check still gates each command.
        // Software policy: three samples spaced 50 ms after real feed,
        // one fresh sample at boundaries without additional movement.
        constexpr unsigned kPostFeedSamples = 3;
        constexpr unsigned kPostFeedSampleMs = 50;

        const unsigned samples = settle == Settle::AFTER_MOTION ? kPostFeedSamples : 1;

        for (unsigned sample = 0; sample < samples; ++sample) {
            std::uint8_t r40 = 0, r41 = 0;
            if (!read_unlocked(gl845::REG_0x40, r40) || !read_unlocked(gl845::REG_0x41, r41))
                return false;

            const gl845::ControllerStatus status{r40, r41};
            if (status.activity_reported() || !status.power_reported() ||
                status.home_reported() != home) return deny_unlocked();

            if (sample + 1 != samples) usb_.pause_ms(kPostFeedSampleMs);
        }
    } catch (...) { return deny_exception_unlocked(OPTICBOOK4800_SITE); }
    return true;
}

bool BoundedScanUsbPort::wait_feed_unlocked()
{
    // Passive observation only. Completion needs motion seen, then the
    // motor reported inactive away from HOME on several samples. Expiry
    // leaves the physical state unknown: the port is poisoned and nothing
    // more is written.
    //
    // Software policy: REG41.FEEDFSH was set at the end of every observed
    // forward feed (vendor and Linux hardware), but it is not a
    // safety condition. Refusing to continue without it would strand the
    // carriage off HOME, whereas the remaining stages are bounded and end
    // with the controller's own return. Its absence is journaled only.
    bool saw_motion = false, saw_feed_finished = false;

    try {
        for (unsigned poll = 0; poll < kFeedPolls; ++poll) {
            std::uint8_t r40 = 0, r41 = 0;
            if (!read_unlocked(gl845::REG_0x40, r40) || !read_unlocked(gl845::REG_0x41, r41))
                return false;

            const gl845::ControllerStatus status{r40, r41};
            const bool moving = status.activity_reported();
            saw_motion = saw_motion || moving;
            saw_feed_finished = saw_feed_finished || status.feed_finished();

            if (saw_motion && !moving && !status.home_reported()) {
                if (!stable_idle_unlocked(Carriage::AWAY, Settle::AFTER_MOTION)) return false;
                if (!saw_feed_finished) {
                    journal_.record(SessionEvent::NOTE_FEEDFSH_NOT_SEEN);
                }

                return true;
            }

            usb_.pause_ms(kFeedPollMs);
        }
    } catch (...) { return deny_exception_unlocked(OPTICBOOK4800_SITE); }
    return deny_unlocked();
}

bool BoundedScanUsbPort::move_unlocked(SessionEvent event)
{
    if (failed_ || moves_ >= kMaxMoves)
        return deny_unlocked();
    // The session transition precedes the command; without it nothing is sent.
    if (!journal_.record(event)) return deny_unlocked();
    ++moves_;

    const std::uint8_t pair[2] = {gl845::REG_0x0F, 0x01};
    return write_pairs_unlocked(pair, 2, kControlTimeoutMs) == 2;
}

unsigned BoundedScanUsbPort::move_commands() const noexcept
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    return moves_;
}

int BoundedScanUsbPort::write_timing_pairs(const std::uint8_t* pairs,
                                                  unsigned length)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (failed_ || stage_ != Stage::PRE_POWER || timing_batches_ >= 3) {
        deny_unlocked();
        return -1;
    }

    // Admission check of the three captured transfer sizes.
    const unsigned first = kTimingBatchOffsets[timing_batches_];
    const unsigned end = kTimingBatchOffsets[timing_batches_ + 1];
    if (!equals_expected(pairs, length, kSessionTimingAddresses.data() + first, end - first, area_)) {
        deny_unlocked();
        return -1;
    }

    // Increment before an uncertain write: even an error is terminal.
    ++timing_batches_;
    return write_pairs_unlocked(pairs, length, kControlTimeoutMs);
}

int BoundedScanUsbPort::write_sensor_pairs(const std::uint8_t* pairs,
                                                  unsigned length)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (failed_ || stage_ != Stage::PRE_POWER || sensor_written_ ||
        timing_batches_ != 3) {
        deny_unlocked();
        return -1;
    }

    const auto& session = session_for(area_);
    std::array<std::uint8_t, kSessionSensorAddresses.size() * 2> expected{};
    unsigned count = 0;
    for (std::size_t i = 0; i < session_sensor_address_count(session_profile(area_)); ++i) {
        const auto address = kSessionSensorAddresses[i];
        std::uint8_t before = 0, after = 0;
        const bool had_e1 = gl845::find_register_value(kE1RegisterProfile, address, before);
        const bool had_after = gl845::find_register_value(session, address, after);
        if (!had_e1 || !had_after) {
            deny_unlocked();
            return -1;
        }

        if (before != after) {
            expected[count++] = address;
            expected[count++] = after;
        }
    }

    if (!pairs || !count || length != count ||
        !std::equal(expected.begin(), expected.begin() + count, pairs)) {
        deny_unlocked();
        return -1;
    }

    sensor_written_ = true;
    return write_pairs_unlocked(pairs, length, kControlTimeoutMs);
}

bool BoundedScanUsbPort::afe_stage_allows_word_unlocked() const noexcept
{
    switch (stage_) {
        case Stage::POWERED:
            return afe_words_ < kInitialAfeWordCount;
        case Stage::CACHED_SHADING:
            return afe_words_ >= kInitialAfeWordCount && afe_words_ < kCachedAfeWordCount;
        case Stage::PRELIMINARY:
        case Stage::DARK:
            return afe_words_ >= kInitialAfeWordCount;
        default:
            return false;
    }
}

int BoundedScanUsbPort::send_afe_batch(const std::uint8_t* pairs,
                                       unsigned length, unsigned timeout_ms)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);

    // Eight initial words at powered HOME; subsequent words either from
    // the stationary calibration or the six restored final gains/offsets.
    const bool cached = stage_ == Stage::CACHED_SHADING;
    const bool stage_ok = afe_stage_allows_word_unlocked();
    if (failed_ || !stage_ok || !sensor_written_) {
        deny_unlocked();
        return -1;
    }

    // Validate the storage and budget before inspecting any command byte.
    if (!pairs || length != kAfeBatchBytes ||
        afe_words_ >= kMaxSessionAfeWrites || !timeout_valid(timeout_ms) ||
        !afe_command_valid(pairs)) {
        deny_unlocked();
        return -1;
    }

    const auto& words = initial_afe_words(session_profile(area_));
    if (afe_words_ < words.size() &&
        (pairs[1] != afe_words_ ||
         ((std::uint16_t(pairs[3]) << 8) | pairs[5]) !=
            words[afe_words_])) {
        deny_unlocked();
        return -1;
    }

    if (cached) {
        const auto expected_address = kCachedAfeOrder[afe_words_ - kInitialAfeWordCount];
        if (pairs[1] != expected_address ||
            (pairs[1] < kAfeOffsetFirst && (pairs[3] != 0 || pairs[5] > kMaxPgaCode))) {
            deny_unlocked("cached AFE order/value mismatch");
            return -1;
        }
    }

    ++afe_words_;
    return write_pairs_unlocked(pairs, length, timeout_ms);
}

bool BoundedScanUsbPort::inspect_powered_calibration_preflight()
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (failed_ || (area_ != ScanProfile::CAPTURED_CROP && !full_area()) ||
        !image_mode_supported())
        return deny_unlocked();
    // Timing and sensor preparation must be complete; no acquisition yet.
    if (stage_ != Stage::PRE_POWER || timing_batches_ != 3 || !sensor_written_)
        return deny_unlocked();
    if (afe_words_ != 0 || calibration_reads_ != 0 ||
        calibration_remaining_ != 0 || shading_uploads_ != 0 ||
        image_requested_) return deny_unlocked();

    // Software policy: independently enforce the pre-power gate at the USB
    // boundary, not only in ScanOwner. Read-only.
    const auto& session = session_for(area_);
    try {
        // Pre-power motor-related and GPIO direction registers remain E1.
        constexpr std::array<std::uint8_t, 9> kE1Fields{{
            gl845::REG_0x01, gl845::REG_0x02, gl845::REG_0x03, gl845::REG_0x04, gl845::REG_0x05,
            gl845::REG_FWDSTEP, gl845::REG_BWDSTEP, gl845::REG_0x6E, gl845::REG_0x6F
        }};
        for (const auto address : kE1Fields) {
            std::uint8_t expected = 0;
            if (!gl845::find_register_value(kE1RegisterProfile, address, expected) ||
                !register_matches_unlocked(address, expected))
                return deny_unlocked();
        }

        // Software policy: refuse a session initialized by the old E1,
        // which left RFHSET at the physically observed zero default.
        if (!register_matches_unlocked(gl845::REG_0x0B, 0x4a) ||
            !register_matches_unlocked(gl845::REG_0xA2, 0x0f))
            return deny_unlocked();

        // Timing and sensor registers already hold their session values.
        for (const auto addr : kSessionTimingAddresses) {
            std::uint8_t expected = 0;
            if (!gl845::find_register_value(session, addr, expected) ||
                !register_matches_unlocked(addr, expected))
                return deny_unlocked();
        }

        for (std::size_t i = 0; i < session_sensor_address_count(session_profile(area_)); ++i) {
            const auto addr = kSessionSensorAddresses[i];
            std::uint8_t expected = 0;
            if (!gl845::find_register_value(session, addr, expected) ||
                !register_matches_unlocked(addr, expected))
                return deny_unlocked();
        }

        std::uint8_t gpio_pins = 0;
        if (!read_unlocked(gl845::REG_0x6C, gpio_pins) ||
            !register_matches_unlocked(gl845::REG_0xAB, 0x00) ||
            !register_matches_unlocked(gl845::REG_0xAC, 0x00))
            return deny_unlocked();
        for (const auto address : kAdditionalSessionRegisters)
            if (!register_matches_unlocked(address, 0x00)) return deny_unlocked();

        // Audit the complete motor/idle snapshot, then re-read both
        // control registers to check they stayed unchanged during it.
        ScanRegisterObserver observer(*this);
        MotorAuditStatus status{};
        if (!observer.read_motor_audit_status(status) ||
            !motor_audit_ready_before_motion(status))
            return deny_unlocked();
        if (status.reg01 != kMainScanClearControl || status.reg02 != kRestedMotorControl)
            return deny_unlocked();
        if (!register_matches_unlocked(gl845::REG_0x01, status.reg01) ||
            !register_matches_unlocked(gl845::REG_0x02, status.reg02))
            return deny_unlocked();
        return true;
    } catch (...) { return deny_exception_unlocked(OPTICBOOK4800_SITE); }
}

bool BoundedScanUsbPort::register_matches_unlocked(std::uint8_t address,
                                                   std::uint8_t expected)
{
    std::uint8_t actual = 0;
    return read_unlocked(address, actual) && actual == expected;
}

constexpr unsigned BoundedScanUsbPort::kLampWarmupMs;  // C++11 ODR definition

bool BoundedScanUsbPort::credit_lamp_warmup(unsigned lit_ms,
                                                  std::uint64_t dark_since_ms,
                                                  ScanClock& clock)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (failed_ || stage_ != Stage::PRE_POWER || register_reads_ != 0 ||
        timing_batches_ != 0 || sensor_written_ || afe_words_ != 0)
        return false;
    lamp_lead_.credit_ms = std::min(lit_ms, kLampWarmupMs);
    lamp_clock_ = &clock;
    dark_since_ms_ = dark_since_ms;
    return true;
}

ScanLampLead BoundedScanUsbPort::lamp_lead() const noexcept
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    return lamp_lead_;
}

unsigned BoundedScanUsbPort::calibration_lamp_pause_unlocked()
{
    unsigned pause = kLampWarmupMs - lamp_lead_.credit_ms;
    if (lamp_clock_ && lamp_lead_.dark_ms < 0) {
        pause = kLampWarmupMs;  // relight never timed: no credit
    } else if (lamp_clock_) {
        // Software policy: lit again at least as long as it was
        // dark, whatever made the dark interval long (host or USB delay),
        // capped at the cold lead. Stricter than Windows (46 ms after 0.43 s).
        const std::uint64_t now = lamp_clock_->now_ms();
        const std::uint64_t relit = now >= relight_at_ms_ ? now - relight_at_ms_ : 0;
        const std::uint64_t dark = static_cast<std::uint64_t>(lamp_lead_.dark_ms);
        lamp_lead_.relit_ms = static_cast<int>(std::min<std::uint64_t>(relit, kMaxReportedLampMs));

        // The feed and USB setup after relighting also warm the lamp.
        // Count that actual time without weakening either lead criterion.
        pause = relit >= pause ? 0 : pause - static_cast<unsigned>(relit);
        if (dark > relit)
            pause = std::max(pause, static_cast<unsigned>(
                std::min<std::uint64_t>(dark - relit, kLampWarmupMs)));
    }

    lamp_lead_.pause_ms = static_cast<int>(pause);
    return pause;
}

void BoundedScanUsbPort::lamp_warmup_pause_unlocked(unsigned total_ms)
{
    while (total_ms != 0) {
        const unsigned step = std::min(total_ms, kLampWarmupPauseMs);
        usb_.pause_ms(step);
        total_ms -= step;
    }
}

bool BoundedScanUsbPort::enter_powered_calibration_session()
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (!inspect_powered_calibration_preflight()) return deny_unlocked();

    // First motor-active write of the session: REG02 0x48 -> 0x78 with the
    // carriage reported at HOME. Journal first, as for every REG0F.
    if (!journal_.record(SessionEvent::SESSION_POWERED)) return deny_unlocked();
    stage_ = Stage::POWERED;

    // The batch relights the lamp (REG03=0x10): end of any credited dark interval.
    const auto powered = powered_session_batch(area_);
    if (!write_batch_unlocked(powered.pairs, powered.count))
        return false;

    if (lamp_clock_) {
        relight_at_ms_ = lamp_clock_->now_ms();
        const std::uint64_t dark = relight_at_ms_ >= dark_since_ms_ ?
                                   relight_at_ms_ - dark_since_ms_ : 0;
        lamp_lead_.dark_ms = static_cast<int>(std::min<std::uint64_t>(dark, kMaxReportedLampMs));
    }

    return true;
}

bool BoundedScanUsbPort::feed_to_calibration_position()
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);

    if (failed_ || stage_ != Stage::POWERED || afe_words_ != kInitialAfeWordCount || moves_ != 0)
        return deny_unlocked();

    try {
        std::uint8_t reg02 = 0;
        if (!stable_idle_unlocked(Carriage::AT_HOME) || !read_unlocked(gl845::REG_0x02, reg02))
            return false;
        if (reg02 != kPoweredSessionMotorControl) return deny_unlocked();

        if (!write_batch_unlocked(kCalibrationFeedBatch.data(),
                                  kCalibrationFeedBatch.size())) return false;

        // Observed (USB): Windows loads only slots 3 and 4 before this
        // feed; slots 0..2 then hold whatever an earlier scan left there.
        // Software policy: after a cold start they are undefined, so the
        // profile's main scan curve (437; 1375 at 600 dpi) is loaded first,
        // ensuring all five slots are initialized before the forward move.
        if (!upload_scan_curve_unlocked(main_curve_cap()) || !upload_feed_curve_unlocked())
            return false;

        if (!stable_idle_unlocked(Carriage::AT_HOME) || !move_unlocked(SessionEvent::CAL_FEED_SENT) ||
            !wait_feed_unlocked())
            return false;

        stage_ = Stage::AT_CALIBRATION;
        return true;
    } catch (...) { return deny_exception_unlocked(OPTICBOOK4800_SITE); }
}

bool BoundedScanUsbPort::enter_calibration_controls(
    ScanCalibrationControls controls)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);

    if (failed_ || calibration_remaining_ != 0 ||
        calibration_control_ != CalibrationControl::NONE ||
        shading_transfer_ != ShadingTransfer::NONE)
        return deny_unlocked();

    try {
        switch (controls) {
        case ScanCalibrationControls::PRELIMINARY: {
            if (stage_ != Stage::AT_CALIBRATION || calibration_reads_ != 0)
                return deny_unlocked();

            // REG02=0x00 in the first batch removes motor phase power.
            if (!upload_stationary_tables_unlocked() ||
                !write_memory_layout_unlocked(false)) return false;

            if (!write_profiled_unlocked(preliminary_a()) ||
                !write_profiled_unlocked(preliminary_b())) return false;

            lamp_warmup_pause_unlocked(calibration_lamp_pause_unlocked());
            stage_ = Stage::PRELIMINARY;

            if (stationary_boundary_ && !stationary_boundary_(usb_, journal_))
                return deny_unlocked("Maintenance observer stopped acquisition at preliminary boundary");
            return true;
        }
        case ScanCalibrationControls::DARK: {
            if (stage_ != Stage::PRELIMINARY || calibration_reads_ != kDarkStageIndex)
                return deny_unlocked();

            // Observed (USB): lamp off, about 300 ms, then the dark batch.
            if (!write_one_unlocked(gl845::REG_0x03, gl845::kLampOffControl)) return false;
            usb_.pause_ms(kLampOffSettleMs);

            auto dark = profile_batch(kDarkBatch, area_, kDarkOverrides);
            if (gray_speed1())
                replace_calibration_maxwd(dark, kFull1200ShadingRgbMaxwd, kFull1200MonoShadingMaxwd);
            if (!write_batch_unlocked(dark.data(), dark.size()) ||
                !counters_clear_unlocked()) return false;
            stage_ = Stage::DARK;
            calibration_control_ = CalibrationControl::PREPARED;
            return true;
        }
        case ScanCalibrationControls::BRIGHT: {
            if (stage_ != Stage::DARK || calibration_reads_ != kBrightStageIndex ||
                shading_uploads_ != 1) return deny_unlocked();
            // Motor-active stage: REG02=0x10 inside the bright batch powers
            // the phases; the following 48-line read moves the carriage.
            if (!stable_idle_unlocked(Carriage::AWAY) ||
                !write_one_unlocked(gl845::REG_0x03, gl845::kLampOnControl))
                return false;
            usb_.pause_ms(kLampRelightMs);

            const auto bright_a = profile_batch(kBrightBatchA, area_, kBrightAOverrides);
            auto bright_b = profile_batch(kBrightBatchB, area_, kBrightBOverrides);
            if (gray_speed1())
                replace_calibration_maxwd(bright_b, kFull1200ShadingRgbMaxwd, kFull1200MonoShadingMaxwd);
            if (!upload_scan_curve_unlocked(bright_curve_cap()) ||
                !write_batch_unlocked(bright_a.data(), bright_a.size()) ||
                !write_batch_unlocked(bright_b.data(), bright_b.size()) ||
                !counters_clear_unlocked()) return false;
            stage_ = Stage::BRIGHT;
            calibration_control_ = CalibrationControl::PREPARED;
            return true;
        }
        }
    } catch (...) { return deny_exception_unlocked(OPTICBOOK4800_SITE); }
    return deny_unlocked();
}

std::vector<StagePair> BoundedScanUsbPort::preliminary_a() const
{
    // Observed (USB, full-size 600 dpi): only LPERIOD changes.
    return profile_batch(kPreliminaryBatchA, area_, kPeriodOverrides);
}

std::vector<StagePair> BoundedScanUsbPort::preliminary_b() const
{
    // Observed (USB, full-size 600 dpi): BUFSEL 0x03 for 512 pixels.
    auto batch = profile_batch(kPreliminaryBatchB, area_, kPreliminaryBOverrides);
    if (gray_speed1())
        replace_calibration_maxwd(batch, kPreliminaryNarrowRgbMaxwd, kFull1200MonoNarrowMaxwd);
    return batch;
}

bool BoundedScanUsbPort::prepare_calibration_line(unsigned step)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    const bool stage_ok = stage_ == Stage::PRELIMINARY && step < kPreliminaryLineCount;
    if (failed_ || !stage_ok || step != calibration_reads_ ||
        calibration_remaining_ != 0 || calibration_control_ != CalibrationControl::NONE)
        return deny_unlocked();

    // Observed (USB): only the third and fourth lines change the window.
    if (step == 2) {
        auto wide = profile_batch(kPreliminaryWideBatch, area_, kPreliminaryWideOverrides);
        if (gray_speed1())
            replace_calibration_maxwd(wide, kFull1200WideRgbMaxwd, kFull1200MonoWideMaxwd);
        if (!write_profiled_unlocked(wide)) return false;
    }

    if (step == 3 && !write_batch_unlocked(kPreliminaryNarrowBatch.data(),
                                           kPreliminaryNarrowBatch.size())) return false;

    // The captured gray-request MAXWD stays at the wide value through
    // preliminary lines 4/5, despite restoring the narrow pixel window.
    if (gray_speed1()) {
        const auto expected = step < 2 ? kFull1200MonoNarrowMaxwd : kFull1200MonoWideMaxwd;
        std::uint8_t hi = 0, lo = 0;
        if (!read_unlocked(gl845::REG_MAXWD_MID, hi) || !read_unlocked(gl845::REG_MAXWD_LOW, lo) ||
            (static_cast<std::uint16_t>(hi) << 8 | lo) != expected)
            return deny_unlocked("1200-dpi gray preliminary MAXWD mismatch");
    }

    // Observed (USB): REG0D=0x07 precedes every one-line start.
    if (!write_one_unlocked(gl845::REG_0x0D, gl845::kClearCountersCommand) ||
        !counters_clear_unlocked())
        return false;
    calibration_control_ = CalibrationControl::PREPARED;
    return true;
}

bool BoundedScanUsbPort::restore_calibration(const CalibrationResult& result)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (failed_ || stage_ != Stage::POWERED ||
        afe_words_ != kInitialAfeWordCount || moves_ != 0)
        return deny_unlocked("cached calibration profile/count mismatch");
    const auto full_width = profile_rgb_frame(area_).width_pixels;
    if (result.area != area_ || result.mode != image_ ||
        !supports_calibration_reuse(area_, image_) ||
        result.shading.logical_bytes != shading_logical_size(full_width) ||
        result.shading.bulk_bytes.size() != shading_padded_size(full_width))
        return deny_unlocked("cached calibration profile/count mismatch");
    for (unsigned i = 0; i < result.afe.size(); ++i) {
        // Result layout is gains R/G/B, then offsets R/G/B.
        const auto max_word = i < 3 ? kMaxPgaCode : kMaxAfeWord;
        if (result.afe[i] > max_word)
            return deny_unlocked("cached AFE word out of range");
    }

    try {
        if (!stable_idle_unlocked(Carriage::AT_HOME) ||
            !register_matches_unlocked(gl845::REG_0x02, kPoweredSessionMotorControl))
            return deny_unlocked("cached calibration not at powered HOME");
        // The two fixed AFE setup words were written by ScanSetup. Restore
        // only gains/offsets, using the same acknowledged three-register
        // encoding; the final table contains dark references AND gains.
        stage_ = Stage::CACHED_SHADING;
        if (!write_memory_layout_unlocked(false)) return false;
        for (const auto address : kCachedAfeOrder) {
            AfeUsbWriter writer(*this);
            if (!writer.write(address, result.afe[address - kAfeGainFirst]))
                return deny_unlocked("cached AFE write failed");
        }

        ShadingUsbWriter writer(*this);
        if (plan_.frame.width_pixels != full_width) {
            const auto table = crop_shading_upload(result.shading, full_width,
                                                   plan_.raw_x0, plan_.frame.width_pixels);
            if (!writer.upload(table, plan_.frame.width_pixels, true))
                return deny_unlocked("cached partial shading upload failed");
        } else if (!writer.upload(result.shading, full_width))
            return deny_unlocked("cached shading upload failed");
        restored_calibration_ = true;
        return true;
    } catch (...) { return deny_exception_unlocked(OPTICBOOK4800_SITE); }
}

void BoundedScanUsbPort::apply_positioning_fields(std::vector<StagePair>& position,
                                                  const MotorFeed& feed) const
{
    // Observed (USB): REG04 selects FILTER=G for gray (0x2A) or color
    // (0x22); REG1E keeps WDTIME 1 with the plan's LINESEL.
    constexpr std::uint8_t kColorFrontend = 0x22;
    constexpr std::uint8_t kGrayFrontend = 0x2a;
    constexpr std::uint8_t kWatchdogTime = 0x10;
    for (auto& pair : position) {
        switch (pair.address) {
        case gl845::REG_0x04: pair.value = gray() ? kGrayFrontend : kColorFrontend; break;
        case gl845::REG_0x1E:
            pair.value = static_cast<std::uint8_t>(kWatchdogTime | plan_.line_selector);
            break;
        case gl845::REG_STEPNO:
        case gl845::REG_FASTNO: pair.value = static_cast<std::uint8_t>(plan_.stepno); break;
        case gl845::REG_0x6A: pair.value = feed.reg6a; break;
        case gl845::REG_FEEDL: pair.value = static_cast<std::uint8_t>(feed.feedl >> 16); break;
        case gl845::REG_FEEDL_MID: pair.value = static_cast<std::uint8_t>(feed.feedl >> 8); break;
        case gl845::REG_FEEDL_LOW: pair.value = static_cast<std::uint8_t>(feed.feedl); break;
        case gl845::REG_STRPIXEL:
            if (full_area()) pair.value = gl845::high_byte(plan_.window.start_pixel);
            break;
        case gl845::REG_STRPIXEL_LOW:
            if (full_area()) pair.value = gl845::low_byte(plan_.window.start_pixel);
            break;
        case gl845::REG_ENDPIXEL:
            if (full_area()) pair.value = gl845::high_byte(plan_.window.end_pixel);
            break;
        case gl845::REG_ENDPIXEL_LOW:
            if (full_area()) pair.value = gl845::low_byte(plan_.window.end_pixel);
            break;
        default: break;  // Every other pair keeps its captured value.
        }
    }
}

bool BoundedScanUsbPort::verify_positioning_unlocked(const std::vector<StagePair>& position,
                                                     const MotorFeed& feed, bool cached)
{
    if (cached) {
        // A new full-length feed, so verify its actual programmed
        // distance (not just the acknowledgement) before motion.
        for (const auto& pair : position) {
            if (pair.address != gl845::REG_0x6A && pair.address != gl845::REG_FEEDL &&
                pair.address != gl845::REG_FEEDL_MID && pair.address != gl845::REG_FEEDL_LOW) continue;
            std::uint8_t actual = 0;
            if (!read_unlocked(pair.address, actual) || actual != pair.value)
                return deny_unlocked("cached positioning feed mismatch");
        }

        // Observed (USB, all four warm Windows pages): SCANFED is
        // left at E1=1, whereas the bright calibration leaves 0.
        std::uint8_t scanfed = 0;
        if (!read_unlocked(gl845::REG_0x1F, scanfed) || scanfed != 1)
            return deny_unlocked("cached SCANFED mismatch");
    }

    const bool dynamic_y = plan_.y_dpi != vertical_dpi(area_);
    if (!cached && (gray_speed1() || dynamic_y || plan_.raw_y0 != 0)) {
        // Confirm the newly computed feed count before REG0F.
        const std::array<StagePair, 4> programmed_feed{{
            {gl845::REG_0x6A, feed.reg6a},
            {gl845::REG_FEEDL, static_cast<std::uint8_t>(feed.feedl >> 16)},
            {gl845::REG_FEEDL_MID, static_cast<std::uint8_t>(feed.feedl >> 8)},
            {gl845::REG_FEEDL_LOW, static_cast<std::uint8_t>(feed.feedl)}
        }};
        for (const auto& pair : programmed_feed) {
            std::uint8_t actual = 0;
            if (!read_unlocked(pair.address, actual) || actual != pair.value)
                return deny_unlocked("Positioning feed mismatch");
        }
    }

    if (dynamic_y) {
        for (const auto address : {gl845::REG_STEPNO, gl845::REG_FASTNO}) {
            std::uint8_t actual = 0;
            if (!read_unlocked(address, actual) || actual != plan_.stepno)
                return deny_unlocked("Dynamic positioning ramp mismatch");
        }
    }

    return true;
}

bool BoundedScanUsbPort::position_calibrated_head()
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);

    const bool cached = stage_ == Stage::CACHED_SHADING && restored_calibration_ &&
                        afe_words_ == kCachedAfeWordCount &&
                        calibration_reads_ == 0 && shading_uploads_ == 1 && moves_ == 0;
    const bool fresh = stage_ == Stage::BRIGHT && calibration_reads_ == kCalibrationStageCount &&
                       shading_uploads_ == 2;

    if (failed_ || (!fresh && !cached) ||
        calibration_remaining_ != 0 ||
        calibration_control_ != CalibrationControl::NONE ||
        shading_transfer_ != ShadingTransfer::NONE)
        return deny_unlocked();

    try {
        // The family retains timing and deletion phase. The plan supplies
        // the main sensor window and compensated feed, including the ramp.
        auto position = profile_batch(kPositionBatch, area_, kPositionOverrides);
        const auto feed = split_motor_feed(cached ? plan_.direct_steps : plan_.position_steps,
                                          0x04);
        apply_positioning_fields(position, feed);

        const auto initial_carriage = cached ? Carriage::AT_HOME : Carriage::AWAY;

        // Observed (USB, Windows gray): the gray SDRAM layout is written
        // after calibration, immediately before the positioning batch.
        if (!stable_idle_unlocked(initial_carriage) ||
            (gray() && !write_memory_layout_unlocked(true)) ||
            !write_batch_unlocked(position.data(), position.size()))
            return false;
        if (!verify_positioning_unlocked(position, feed, cached)) return false;

        // Prepare the curves before the final fresh idle check and feed.
        if ((cached && !upload_scan_curve_unlocked(main_curve_cap())) ||
            !upload_feed_curve_unlocked())
            return false;
        if (!stable_idle_unlocked(initial_carriage) ||
            !move_unlocked(SessionEvent::POSITION_FEED_SENT) || !wait_feed_unlocked())
            return false;
        // Observed (USB): the 300-dpi scan curve is loaded next, then
        // REG02=0x30 is the first pair of the main batch. It is sent alone
        // here so the owner can verify the motor state before the remaining,
        // non-motor pairs. Datasheet: AGOHOME acts after a finished scan;
        // observed: no motion follows this write while idle.
        if ((!cached && !upload_scan_curve_unlocked(main_curve_cap())) ||
            !write_one_unlocked(gl845::REG_0x02, kMainMotorControl))
            return false;
        stage_ = Stage::POSITIONED;
        return true;
    } catch (...) { return deny_exception_unlocked(OPTICBOOK4800_SITE); }
}

bool BoundedScanUsbPort::stage_main_image_registers()
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (failed_ || stage_ != Stage::POSITIONED) return deny_unlocked();
    try {
        // Keep the existing write order and session timing. All variable
        // main-frame fields come from the same plan as readback and USB budget.
        auto main = profile_batch(kMainBatch, area_, kPeriodOverrides);
        for (auto& pair : main)
            for (const auto& field : plan_.mode_bytes)
                if (pair.address == field.address) pair.value = field.value;
        if (!write_batch_unlocked(main.data(), main.size()))
            return false;

        // Observed (USB): three identical linear 256-entry gamma tables of
        // little-endian 16-bit values, entry i = min(65535, 256 x (i + 1)).
        constexpr unsigned kGammaEntries = 256;
        constexpr std::uint32_t kGammaTableBytes = 2 * kGammaEntries;
        std::vector<std::uint8_t> gamma(kGammaTableBytes);
        for (unsigned i = 0; i < kGammaEntries; ++i) {
            const unsigned value = std::min(65535u, (i + 1) * 256u);
            gamma[2 * i] = static_cast<std::uint8_t>(value);
            gamma[2 * i + 1] = static_cast<std::uint8_t>(value >> 8);
        }

        for (const auto address : kGammaAddresses)
            if (!upload_unlocked(address, kGammaTableBytes, gamma)) return false;
        stage_ = Stage::MAIN_STAGED;
        return true;
    } catch (...) { return deny_exception_unlocked(OPTICBOOK4800_SITE); }
}

bool BoundedScanUsbPort::trigger_main_image()
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (failed_ || stage_ != Stage::MAIN_STAGED) return deny_unlocked();
    try {
        if (restored_calibration_) {
            lamp_warmup_pause_unlocked(calibration_lamp_pause_unlocked());
            std::uint8_t scanfed = 0;
            if (!read_unlocked(gl845::REG_0x1F, scanfed) || scanfed != 1)
                return deny_unlocked("cached main SCANFED mismatch");
        }

        std::uint8_t reg01 = 0, reg02 = 0;
        if (!stable_idle_unlocked(Carriage::AWAY) || !counters_clear_unlocked() ||
            !read_unlocked(gl845::REG_0x02, reg02)) return false;
        if (reg02 != kMainMotorControl) return deny_unlocked();
        stage_ = Stage::MAIN_STARTED;
        if (!write_one_unlocked(gl845::REG_0x01, kMainScanEnableControl) ||
            !read_unlocked(gl845::REG_0x01, reg01))
            return false;
        if (reg01 != kMainScanEnableControl) return deny_unlocked();
        return move_unlocked(SessionEvent::MAIN_SCAN_SENT);
    } catch (...) { return deny_exception_unlocked(OPTICBOOK4800_SITE); }
}

bool BoundedScanUsbPort::clear_main_scan_enable()
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (failed_ || stage_ != Stage::MAIN_STARTED || !image_requested_ ||
        image_remaining_ != 0) return deny_unlocked();

    // Observed (USB, RGB 300 dpi): Windows first reads SCANFSH=1 while
    // MOTORENB can still be set (REG41=0xD5), THEN turns off the lamp
    // and clears SCAN. A completed bulk read is not proof of scan finish.
    // Software policy: fail closed, without ANY further write, if that
    // read-only observation is absent or its USB response is ambiguous.

    try {
        bool finished = false;
        for (unsigned i = 0; i < kMainScanFinishPolls; ++i) {
            std::uint8_t status = 0;
            if (!read_unlocked(gl845::REG_0x41, status)) return false;
            if ((status & gl845::REG_0x41_PWRBIT) == 0) return deny_unlocked();
            if (status & gl845::REG_0x41_SCANFSH) {
                finished = true;
                break;
            }

            if (i + 1 < kMainScanFinishPolls)
                usb_.pause_ms(kMainScanFinishPollMs);
        }

        if (!finished) return deny_unlocked();
    } catch (...) { return deny_exception_unlocked(OPTICBOOK4800_SITE); }
    if (!journal_.record(SessionEvent::IMAGE_COMPLETE)) return deny_unlocked();
    stage_ = Stage::SCAN_CLEARED;

    std::uint8_t reg01 = 0;
    if (!write_one_unlocked(gl845::REG_0x03, gl845::kLampOffControl) ||
        !write_one_unlocked(gl845::REG_0x01, kMainScanClearControl) ||
        !read_unlocked(gl845::REG_0x01, reg01))
        return false;
    return reg01 == kMainScanClearControl || deny_unlocked();
}

bool BoundedScanUsbPort::await_passive_home_idle()
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (failed_ || stage_ != Stage::SCAN_CLEARED) return deny_unlocked();

    // Observed (USB, performance captures): return takes about 2.5 s;
    // Windows ends its trace while returning. Normal acquisition uses a
    // shorter polling interval and two matching HOME/idle observations,
    // plus a fresh pre-rest check. Keep the finalized cancellation pacing.
    // Read-only observations cannot stop a moving carriage. If HOME is not
    // observed, the entire session becomes uncertain and cannot be reused.
    // Software policy: normal return and cancellation have separate
    // observed/validated sampling cadences; both cap at ~30 s.
    constexpr unsigned kCancelReturnPolls = 120;
    constexpr unsigned kNormalReturnPolls = 600;
    constexpr unsigned kCancelReturnPollMs = 250;
    constexpr unsigned kNormalReturnPollMs = 50;
    constexpr unsigned kCancelStableSamples = 3;
    constexpr unsigned kNormalStableSamples = 2;
    constexpr unsigned kReturnDeadlineSeconds = 30;

    const unsigned max_polls = cancelling_ ? kCancelReturnPolls : kNormalReturnPolls;
    const unsigned poll_interval_ms = cancelling_ ? kCancelReturnPollMs : kNormalReturnPollMs;
    const unsigned required_stable = cancelling_ ? kCancelStableSamples : kNormalStableSamples;

    struct Snapshot { std::uint8_t reg01, reg02, reg40, reg41; };
    Snapshot last{};
    unsigned stable = 0;

    // The poll cap limits USB operations even on a synthetic clock; the
    // monotonic deadline includes real I/O time.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(kReturnDeadlineSeconds);
    try {
        for (unsigned i = 0; i < max_polls; ++i) {
            if (std::chrono::steady_clock::now() >= deadline)
                return deny_unlocked(cancelling_ ? "cancel: HOME wait expired" : "HOME wait expired");

            Snapshot now{};
            if (!read_unlocked(gl845::REG_0x01, now.reg01) ||
                !read_unlocked(gl845::REG_0x02, now.reg02) ||
                !read_unlocked(gl845::REG_0x40, now.reg40) ||
                !read_unlocked(gl845::REG_0x41, now.reg41)) return deny_unlocked();

            const gl845::ControllerStatus status{now.reg40, now.reg41};
            if (cancelling_ && (now.reg01 != kMainScanClearControl || now.reg02 != kMainMotorControl ||
                                !status.power_reported()))
                return deny_unlocked("cancel return: control state or power lost");

            const bool home_idle = (now.reg01 & gl845::REG_0x01_SCAN) == 0 &&
                                   !status.activity_reported() && status.power_reported() &&
                                   status.home_reported() && !status.frontend_busy();
            const bool same = stable != 0 && now.reg01 == last.reg01 &&
                              now.reg02 == last.reg02 &&
                              now.reg40 == last.reg40 &&
                              now.reg41 == last.reg41;

            if (home_idle)
                stable = same ? stable + 1 : 1;
            else
                stable = 0;
            last = now;

            if (stable >= required_stable) {
                if (std::chrono::steady_clock::now() >= deadline)
                    return deny_unlocked(cancelling_ ? "cancel: HOME wait expired" : "HOME wait expired");

                // Software policy: a current HOME observation is required
                // before the subsequent motor-phase power-down write.
                if (!journal_.record(SessionEvent::HOME_IDLE_OBSERVED))
                    return deny_unlocked("HOME observation journal write failed");

                stage_ = Stage::HOME_CONFIRMED;
                return true;
            }

            if (i + 1 != max_polls) usb_.pause_ms(poll_interval_ms);
        }
    } catch (...) { return deny_exception_unlocked(OPTICBOOK4800_SITE); }
    // Diagnostic text only: the last register reads in the failure report show
    // what the controller kept answering.
    return deny_unlocked(cancelling_ ? "cancel: HOME/idle not observed within the poll limit" :
                                       "HOME/idle not observed within the poll limit");
}

bool BoundedScanUsbPort::rest_after_home()
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (failed_ || stage_ != Stage::HOME_CONFIRMED) return deny_unlocked();

    // Software policy: phase power is removed
    // only from a freshly re-observed stable HOME/idle state.
    if (!stable_idle_unlocked(Carriage::AT_HOME,
                              cancelling_ ? Settle::AFTER_MOTION : Settle::ONE_SAMPLE)) return false;
    if (!write_one_unlocked(gl845::REG_0x02, kRestedMotorControl)) return false;
    if (cancelling_) {
        // A separate terminal journal record is allowed only after the
        // restored control state and empty image buffer have been verified.
        MotorAuditStatus status{};
        if (!read_motor_status(status) || status.reg01 != kMainScanClearControl ||
            status.reg02 != kRestedMotorControl)
            return deny_unlocked("cancel: rested state not confirmed");
        const auto observed = status.controller();
        if (observed.activity_reported() || !observed.power_reported() ||
            !observed.home_reported() || observed.frontend_busy() ||
            !observed.buffer_empty() || status.valid_words != 0)
            return deny_unlocked("cancel: rested state not confirmed");
    }

    // A physical idle readback and an acknowledged phase-power write do
    // not turn a failed session transition into a completed acquisition.
    if (!journal_.record(cancelling_ ? SessionEvent::CANCEL_RESTED :
                                          SessionEvent::SCAN_RESTED))
        return deny_unlocked("scan completion journal write failed");
    stage_ = Stage::RESTED;
    return true;
}

bool BoundedScanUsbPort::cancel_cleanup_probe_unlocked(std::uint8_t& core,
                                                       std::uint8_t* discard)
{
    // Observed (USB): core index 0, then four bytes at gamma AHB (not
    // another image request; contents irrelevant). Reuse the same
    // response byte and buffer as for transfer termination.
    return usb_.control_in(kVendorIn, kCoreRequest, kReadValue, 0, &core, 1,
                           kCancelControlTimeoutMs) == 1 &&
           core == 0 &&
           usb_.control_out(kVendorOut, kAsicRequest, kAhbTransferValue,
                            kAhbReadIndex, kCancelCleanupDescriptor.data(),
                            kCancelCleanupDescriptor.size(), kCancelControlTimeoutMs) ==
               static_cast<int>(kCancelCleanupDescriptor.size()) &&
           read_header_ack_unlocked() &&
           usb_.bulk_in(kBulkInEndpoint, discard, kCancelCleanupReadBytes,
                        kCancelBulkTimeoutMs) == kCancelCleanupReadBytes;
}

bool BoundedScanUsbPort::cancel_cleanup_controls_unlocked(std::uint8_t& status)
{
    // Observed (USB): REG06=10, REG02=30 retains AGOHOME/MTRPWR;
    // two separate power observations precede the lamp pulse. Neither
    // read can substitute for the other.
    return register_matches_unlocked(gl845::REG_0x06, 0x10) &&
           write_one_unlocked(gl845::REG_0x02, kMainMotorControl) &&
           read_unlocked(gl845::REG_0x41, status) && (status & gl845::REG_0x41_PWRBIT) &&
           read_unlocked(gl845::REG_0x41, status) && (status & gl845::REG_0x41_PWRBIT) &&
           write_one_unlocked(gl845::REG_0x03, gl845::kLampOnControl) &&
           write_one_unlocked(gl845::REG_0x03, gl845::kLampOffControl);
}

bool BoundedScanUsbPort::cancel_image_and_rest()
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (failed_ || cancelling_ || !full_platen(area_) ||
        stage_ != Stage::MAIN_STARTED || !image_requested_)
        return deny_unlocked("cancel: not at an unfinished main-image packet boundary");
    if (image_remaining_ <= kCancelImagePacketBytes || image_remaining_ == image_bytes() ||
        (image_bytes() - image_remaining_) % kCancelImagePacketBytes != 0)
        return deny_unlocked("cancel: not at an unfinished main-image packet boundary");
    try {
        if (!journal_.record(SessionEvent::CANCEL_REQUESTED)) return deny_unlocked();
        cancelling_ = true;

        // Identical successful suffix in all seven Windows cancellations:
        // drain one packet of the outstanding AHB read, then USB-core 8D.
        // The latter releases the image transfer; its silicon semantics
        // are unknown. Never issue it following a failed USB transaction.
        std::array<std::uint8_t, kCancelImagePacketBytes> discard{};
        const std::uint8_t zero = 0;
        if (usb_.bulk_in(kBulkInEndpoint, discard.data(), discard.size(), kCancelBulkTimeoutMs) !=
            static_cast<int>(discard.size()))
            return deny_unlocked("cancel: image transfer termination failed");
        // Observed (USB, seven Windows cancellations; HARDWARE.md):
        // tail completion to 8D submission is 14.328-15.433 ms. Match the
        // approximate pacing; a silicon minimum has not been established.
        usb_.pause_ms(kCancelTailToCoreMs);
        if (usb_.control_out(kVendorOut, kCoreRequest, kCloseAhbRequest, 0, &zero, 1,
                             kCancelControlTimeoutMs) != 1 ||
            !read_header_ack_unlocked())
            return deny_unlocked("cancel: image transfer termination failed");
        std::uint8_t core = 0, status = 0;

        // The vendor closure polls while core status bits 2/3 are set.
        // All seven traces reach 0x12 on the first sample. A short bounded
        // read-only wait tolerates a delayed acknowledgement, not a retry
        // of 8D or a guessed response value.
        for (unsigned i = 0; i < kCancelCorePolls; ++i) {
            const int count = usb_.control_in(kVendorIn, kCoreRequest, kReadValue,
                                             kCoreTransferStatusIndex, &core, 1,
                                             kCancelControlTimeoutMs);
            if (count != 1)
                return deny_unlocked("cancel: core status USB count/error", count, 1);
            if ((core & kCancelCoreBusyMask) == 0) break;
            if (i + 1 < kCancelCorePolls) usb_.pause_ms(kCancelCorePollMs);
        }

        if ((core & kCancelCoreBusyMask) != 0)
            return deny_unlocked("cancel: core remains busy", core, 0);
        if (core != kObservedCancelCoreCompletion) {
            char text[64];
            std::snprintf(text, sizeof text, "cancel: completed core status 0x%02x",
                          static_cast<unsigned>(core));
            logging::log(logging::Level::Info, "scan", text);
        }
        if (!read_unlocked(gl845::REG_0x41, status) || !(status & gl845::REG_0x41_PWRBIT))
            return deny_unlocked("cancel: transfer termination status invalid");
        image_remaining_ = 0;
        if (!journal_.record(SessionEvent::IMAGE_INTERRUPTED)) return deny_unlocked();

        // AGOHOME was armed before REG0F by the validated main start.
        // Clearing SCAN is the early-return boundary, not a new feed.
        if (!journal_.record(SessionEvent::CANCEL_RETURNING_HOME) ||
            !write_one_unlocked(gl845::REG_0x03, gl845::kLampOnControl) ||
            !write_one_unlocked(gl845::REG_0x03, gl845::kLampOffControl) ||
            !write_one_unlocked(gl845::REG_0x01, kMainScanClearControl))
            return deny_unlocked("cancel: scan clear failed");
        // Observed (USB, same seven captures): SCAN-clear acknowledgement
        // to core-index-zero submission is 2.015-3.028 ms. Reproduce this
        // approximate interval, not a proven hardware settling requirement.
        usb_.pause_ms(kCancelClearToCoreMs);
        if (!cancel_cleanup_probe_unlocked(core, discard.data()) ||
            !cancel_cleanup_controls_unlocked(status))
            return deny_unlocked("cancel: post-clear cleanup failed");
        stage_ = Stage::SCAN_CLEARED;
        return await_passive_home_idle() && rest_after_home();
    } catch (...) {
        return deny_exception_unlocked(OPTICBOOK4800_SITE, "cancel: transport exception");
    }
}

bool BoundedScanUsbPort::write_reg01(std::uint8_t value)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (failed_ || calibration_remaining_ != 0)
        return deny_unlocked();
    const bool stationary = stage_ == Stage::PRELIMINARY || stage_ == Stage::DARK;
    try {
        if ((value == kStationaryScanEnableControl && stationary) ||
            (value == kMainScanEnableControl && stage_ == Stage::BRIGHT)) {
            // Scan enable for one prepared calibration stage only. The
            // main-image enable is internal to trigger_main_image().
            if (calibration_control_ != CalibrationControl::PREPARED) return deny_unlocked();
            calibration_control_ = CalibrationControl::SCAN_ENABLED;
            return write_one_unlocked(gl845::REG_0x01, value);
        }

        if ((value == kStationaryScanClearControl && stationary) ||
            (value == kMainScanClearControl && stage_ == Stage::BRIGHT)) {
            if (calibration_control_ != CalibrationControl::CLEAR_PENDING) return deny_unlocked();
            calibration_control_ = CalibrationControl::NONE;

            // Observed (USB): Windows clears about 100 ms after the last
            // bright byte, when the 48-line movement has already ended.
            if (value == kMainScanClearControl) usb_.pause_ms(kBrightClearDelayMs);

            // Not a motor stop: the wait below only observes.
            return write_one_unlocked(gl845::REG_0x01, value) && await_scan_idle_unlocked();
        }
    } catch (...) { return deny_exception_unlocked(OPTICBOOK4800_SITE); }
    return deny_unlocked();
}

bool BoundedScanUsbPort::write_reg0f_one()
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (failed_ || calibration_control_ != CalibrationControl::SCAN_ENABLED ||
        calibration_reads_ >= kCalibrationStageCount || calibration_remaining_ != 0)
        return deny_unlocked();
    calibration_control_ = CalibrationControl::STARTED;
    return move_unlocked(kCalibrationStartEvents[calibration_reads_]);
}


} // namespace opticbook4800
