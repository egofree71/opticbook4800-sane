// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_E1_CORE_H
#define BACKEND_OPTICBOOK4800_E1_CORE_H

/**
 * @file
 * @brief Shared E1 state recognition and E1 application.
 *
 * E1Link shares the fixed preparation sequence between the backend and
 * offline simulators.
 *
 * Software policy:
 *  - only the complete observed cold snapshot permits the E1 writes;
 *  - a recognized idle E1 snapshot is kept, never rewritten;
 *  - any other snapshot is refused without a single write;
 *  - a write or readback failure is never retried.
 *
 * A recognized E1 state says nothing about the mechanical origin: HOME is
 * a controller report and the carriage may rest anywhere behind the HOME
 * edge. See sane/backend/opticbook4800/opticbook4800_lock_position.h for the separate property.
 */

#include "opticbook4800_e1_profile.h"
#include "opticbook4800_timing_profile.h"
#include "opticbook4800_scan_session_reference.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <ostream>
#include <sstream>
#include <stdexcept>
#include <string>

namespace opticbook4800 {
namespace e1core {

/** @brief Control-transfer seam (libusb semantics: byte count or < 0). */
class E1Link {
public:
    virtual ~E1Link() = default;
    /** @brief Performs one USB control transfer, with a byte-count result or negative error; timeout in ms. */
    virtual int control(std::uint8_t request_type, std::uint8_t request,
                        std::uint16_t value, std::uint16_t index,
                        unsigned char* data, std::uint16_t length,
                        unsigned timeout_ms) = 0;
    /** @brief Delays by duration_ms milliseconds. */
    virtual void pause_ms(unsigned duration_ms) = 0;
};

using Pair = E1RegisterPair;
constexpr std::array<unsigned, 4> kChunkLengths{{32, 32, 32, 7}};

constexpr std::array<std::uint8_t, 26> kBaselineRegisters{{
    0x01, 0x02, 0x03, 0x05, 0x06, 0x0b, 0x16, 0x18, 0x1d,
    0x38, 0x39, 0x6a, 0x6b, 0x6c, 0x6d, 0x6e, 0x6f, 0x80,
    0x9d, 0xa2, 0xa6, 0xa7, 0xa8, 0xa9, 0x40, 0x41
}};

/** Formats a register byte as a hexadecimal string. */
std::string hex8(std::uint8_t value);

/** @brief Formats an ASIC address and its observed byte to out; no device access. */
void print_reg(std::ostream& out, std::uint8_t address, std::uint8_t value);

/**
 * @brief Validates the fixed E1 profile against the software safety invariants.
 * @throws std::runtime_error On duplicate, forbidden or unexpected register values.
 * Pure validation; no scanner I/O.
 */
void validate_profile();

/**
 * @brief Names the outcome of one register read `C0/04/008E`, 2 bytes.
 *
 * `result` is the transport's return value: a negative libusb error code
 * (no data stage completed), or the number of bytes received. The second
 * byte must be the GL845 link marker 0x55. The buffer is zeroed before the
 * request, so a short transfer shows marker 0x00. Text only; no request.
 */
std::string describe_register_read(int result, const unsigned char data[2]);

/**
 * @brief Reads and validates one ASIC register response, including the link marker.
 * @throws std::runtime_error On failed, short or malformed response; no retry.
 */
std::uint8_t read_reg(E1Link& link, std::uint8_t address);

/** @brief Register values in the fixed kBaselineRegisters order, not a live device handle. */
struct Snapshot {
    std::array<std::uint8_t, kBaselineRegisters.size()> values{};
    /** Returns a captured register value; throws if the address is absent from the snapshot. */
    std::uint8_t get(std::uint8_t address) const
    {
        for (std::size_t i = 0; i < kBaselineRegisters.size(); ++i)
            if (kBaselineRegisters[i] == address) return values[i];
        throw std::logic_error("Register absent from snapshot");
    }

    /** The REG40/41 pair of this snapshot, decoded without any read. */
    gl845::ControllerStatus status() const
    {
        return {get(gl845::REG_0x40), get(gl845::REG_0x41)};
    }
};

/** @brief Collects the baseline registers with validated reads and logs them; failure throws. */
Snapshot snapshot(E1Link& link, std::ostream& out, const char* label);

/**
 * @brief True when the snapshot reports REG01.SCAN, REG02.MTRPWR or any
 *        controller activity bit (ControllerStatus::activity_reported()).
 *
 * Shared by the idle admission and the HOME recovery classifier; a false
 * result is a register report, not evidence of physical rest.
 */
bool reports_scan_or_motor_activity(const Snapshot& snap);

/** @brief Reads REG42-45 then REG48-4D; false at the first nonzero byte (no further read). Read failures throw. */
bool counters_zero(E1Link& link);

/** Expected HOME sensor reading (REG41.HOMESNR). */
enum class HomeSensor {
    AT_HOME,   ///< Every path.
    OFF_HOME   ///< HOME recovery only: carriage left in front of HOME by a failed scan.
};

/** Baseline required on top of the idle checks. */
enum class IdleBaseline {
    ANY,       ///< Idle only: no scan, motor power, motion or motor enable.
    COLD       ///< Also the observed cold power/GPIO baseline (before E1).
};

/**
 * @brief Refuses a controller that scans, moves, powers the motor or reads
 *        the wrong HOME state; with IdleBaseline::COLD, also any other baseline.
 * @throws std::runtime_error On refusal; nothing is written.
 */
void require_idle(const Snapshot& snap, IdleBaseline baseline,
                  HomeSensor home = HomeSensor::AT_HOME);

// Observed (Linux hardware, cold and post-E1): repeatable raw snapshots.
// Pin-value ports REG6C/6D/A6 are excluded; REGA8[2:0] may read pin levels.
// These signatures recognize known states, not every possible device change.


/** @brief Recognizes the captured cold-state signature, with the selected reported HOME bit. */
bool matches_observed_cold(const Snapshot& snap, HomeSensor home = HomeSensor::AT_HOME);

/** @brief Matches idle E1 with the supplied timing mode and controller period. */
bool matches_e1_with_timing(const Snapshot& snap,
                                   std::uint8_t mode, std::uint16_t period);

/** @brief Recognizes the observed idle-E1 register signature; does not prove mechanical origin. */
bool matches_observed_e1(const Snapshot& snap);

/** @brief Result of the read-only classification. */
enum class E1State { COLD, IDLE_E1, UNKNOWN };

/** Pure function of one snapshot; it never touches the device. */
E1State classify_snapshot(const Snapshot& snap);

/** Returns the stable diagnostic name of the classified E1 state. */
const char* e1_state_name(E1State state);

/** @brief Sends a bounded slice of the fixed E1 register profile; throws on incomplete transfer. */
void write_chunk(E1Link& link, std::size_t start, unsigned count);

// Derived (binary analysis; GL845 rev. 1.02, pp. 30, 63): the Windows
// driver programs RFHSET while SDRAM is disabled, then applies a rising
// ENBDRAM edge and allows 100 ms for initialization. Physically validated
// on Linux hardware (referencing and complete scans).
// Software policy: these three fixed writes are never retried or sent when
// the expected pre-sequence idle state is absent.
void initialize_sdram_after_e1(E1Link& link, std::ostream& out,
                               HomeSensor home = HomeSensor::AT_HOME);

/**
 * @brief Full E1 profile readback (reads only).
 *
 * Datasheet (GL845 rev. 1.02, pp. 53, 64): REG6C/6D and REGA6 are
 * GPIO pin ports; read values can differ from their output latch values.
 * REGA8[2:0] are also GPIO pins; only [6:3] are output/direction bits.
 * REGA7, REG6E and REG6F are GPIO directions and still require equality.
 * REG0D is a write-one command register, not a stored configuration.
 */
void verify_profile_readback(E1Link& link);

/** The four E1 chunks with the status check after each; no retry. */
void write_profile_chunks(E1Link& link, std::ostream& out,
                          HomeSensor home = HomeSensor::AT_HOME);

/** @brief Applies the fixed USB-core setup writes; throws on transfer failure. */
void write_usb_core(E1Link& link, std::ostream& out);

/** @brief Applies the cold E1 setup, SDRAM sequence and readback; caller must establish the allowed cold state. */
void apply_profile(E1Link& link, std::ostream& out, HomeSensor home = HomeSensor::AT_HOME);

// Software policy: E1 must already be applied and the motor inactive.
// This is a reported ASIC state, not independent evidence of physical HOME.
void check_afe_preflight(E1Link& link, HomeSensor home = HomeSensor::AT_HOME);

/** How the previous session ended: normal rest, or the cancellation suffix. */
enum class RestedEnd { COMPLETED, CANCELLED };

/**
 * @brief Recognized post-scan rested state (26-register snapshot).
 *
 * The state left by the standard Speed4, Speed2 and Speed1 profiles in RGB
 * or gray (`SCAN_RESTED`: automatic return, three stable HOME/idle samples,
 * phases off). The Vref REG80 selects the profile whose values are
 * acceptable: FF for Speed4 (REG18=13, LPERIOD 0x0DAC); FA for Speed2
 * (REG18=01, LPERIOD 0x157C) or Speed1 (REG18=01, LPERIOD 0x2AF8). A
 * Speed2 or Speed1 Vref requires its whole tuple; values of two different
 * profiles are never accepted together.
 * REG04 and the SDRAM banks are not part of this snapshot; REG04 is checked
 * at reapplication. The registers that the session itself rewrites may hold either their
 * E1 value or the final value of that session (identical for the cropped
 * and full-area profiles); every other snapshot register must keep its E1
 * value. FEEDFSH may be set (Windows reads REG41=0xF8 at the start of its
 * following session). This is a register-level recognition only: it says
 * nothing about the mechanical origin (AGOHOME parking, not referenced).
 * @param expected If non-null, additionally require the exact final profile
 * timing tuple for calibration reuse rather than an E1-compatible tuple.
 */
bool matches_rested_session(const Snapshot& snap, RestedEnd end = RestedEnd::COMPLETED,
                            const SessionProfile* expected = nullptr);

/** Idle E1 registers, FEEDFSH either (state after a warm reapplication). */
bool matches_e1_any_feed_flag(const Snapshot& snap);

/**
 * @brief Warm reapplication of the E1 register block on a rested session.
 *
 * Observed (USB, successive scans and full-platen RGB 300 dpi): each
 * session writes USB-core 0x10/0x13 and the register block without repeating
 * SDRAM ENBDRAM/RFHSET (no REGA2 write). Linux follows this pattern:
 * the same four E1 chunks and USB-core writes as from cold, no SDRAM
 * sequence (REG0B/A2 must already read 0x4A/0x0F and are re-read after),
 * then REG0D=0x07 (counter clear, the value of the validated scan path),
 * zero counters, full E1 readback and an idle E1 snapshot (FEEDFSH either).
 * Throws on any mismatch; never retried.
 * @param wrote_any Set to true once a write may have reached the device.
 */
void reapply_e1_on_rested_session(E1Link& link, std::ostream& out,
                                  bool* wrote_any = nullptr, RestedEnd end = RestedEnd::COMPLETED);

/** @brief What ensure_e1_ready() found and did. */
enum class E1Preparation { APPLIED_FROM_COLD, KEPT_IDLE_E1 };

/**
 * @brief Recognizes cold or idle E1 and prepares it if required.
 *
 * Known cold: E1 once (with SDRAM). Known idle E1: kept, no write.
 * Otherwise: refused before any write. Throws on every failure.
 * @param wrote_any Set to true as soon as an E1 write may have reached the
 *        device; it lets a caller tell a clean refusal from a failed write.
 */
E1Preparation ensure_e1_ready(E1Link& link, std::ostream& out,
                                     bool* wrote_any = nullptr);

} // namespace e1core
} // namespace opticbook4800
#endif
