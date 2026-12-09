// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_SESSION_EVENT_H
#define BACKEND_OPTICBOOK4800_SESSION_EVENT_H

/** @file @brief The closed set of session transitions recorded before and after motion. */
#include <cstdint>

namespace opticbook4800 {

/**
 * @brief One process-local session transition.
 *
 * The enumerators are the only values the journal accepts, so a misspelled
 * transition no longer compiles and an admission rule cannot silently depend
 * on a name that nothing records. event_name() gives the stable text written
 * to the `session` records of scanner.log; renaming an enumerator is a log
 * format change.
 */
enum class SessionEvent : std::uint8_t {
    NONE,                       ///< No transition recorded yet (initial state; never recorded).

    // Scan session
    BEGIN_SCAN,
    E1_APPLY,
    E1_REAPPLY,
    E1_REAPPLIED,
    E1_READY,
    E1_KEPT,
    E1_FAILED,
    SESSION_POWERED,
    CAL_FEED_SENT,
    CAL_LINE_1_SENT,
    CAL_LINE_2_SENT,
    CAL_LINE_3_SENT,
    CAL_LINE_4_SENT,
    CAL_LINE_5_SENT,
    CAL_DARK_SENT,
    CAL_BRIGHT_SENT,
    POSITION_FEED_SENT,
    MAIN_SCAN_SENT,
    IMAGE_COMPLETE,
    IMAGE_INTERRUPTED,
    HOME_IDLE_OBSERVED,
    HOME_COLD_OBSERVED,
    CANCEL_REQUESTED,
    CANCEL_RETURNING_HOME,
    SCAN_RESTED,
    CANCEL_RESTED,
    ABORTED_PREPOWER,
    POSITION_UNVERIFIED,
    UNCERTAIN,

    // LockPosition
    LOCK_BEGIN,
    LOCK_POWER,
    LOCK_FWD_SENT,
    LOCK_FWD_IDLE,
    LOCK_REV_SENT,
    LOCK_REV_HOME,
    LOCK_HOMED,
    LOCK_SHALLOW_HOMED,
    LOCK_RESTED,
    LOCK_ABORTED,
    NOTE_FEEDFSH_NOT_SEEN,

    // HOME recovery
    BEGIN_RECOVERY,
    RECOVERY_POWER,
    RECOVERY_REV_SENT,
    RECOVERY_REV_HOME,
    RECOVERY_HOMED,
    RECOVERY_REFUSED_PREPOWER,

    // Maintenance tools
    VALIDATION_CAL_IDLE,
};

/**
 * Text of @p event as written to scanner.log. There is deliberately no
 * default case: with -Wswitch (part of -Wall) a new enumerator without a
 * name does not compile.
 */
inline const char* event_name(SessionEvent event) noexcept
{
    switch (event) {
    case SessionEvent::NONE: return "NONE";
    case SessionEvent::BEGIN_SCAN: return "BEGIN_SCAN";
    case SessionEvent::E1_APPLY: return "E1_APPLY";
    case SessionEvent::E1_REAPPLY: return "E1_REAPPLY";
    case SessionEvent::E1_REAPPLIED: return "E1_REAPPLIED";
    case SessionEvent::E1_READY: return "E1_READY";
    case SessionEvent::E1_KEPT: return "E1_KEPT";
    case SessionEvent::E1_FAILED: return "E1_FAILED";
    case SessionEvent::SESSION_POWERED: return "SESSION_POWERED";
    case SessionEvent::CAL_FEED_SENT: return "CAL_FEED_SENT";
    case SessionEvent::CAL_LINE_1_SENT: return "CAL_LINE_1_SENT";
    case SessionEvent::CAL_LINE_2_SENT: return "CAL_LINE_2_SENT";
    case SessionEvent::CAL_LINE_3_SENT: return "CAL_LINE_3_SENT";
    case SessionEvent::CAL_LINE_4_SENT: return "CAL_LINE_4_SENT";
    case SessionEvent::CAL_LINE_5_SENT: return "CAL_LINE_5_SENT";
    case SessionEvent::CAL_DARK_SENT: return "CAL_DARK_SENT";
    case SessionEvent::CAL_BRIGHT_SENT: return "CAL_BRIGHT_SENT";
    case SessionEvent::POSITION_FEED_SENT: return "POSITION_FEED_SENT";
    case SessionEvent::MAIN_SCAN_SENT: return "MAIN_SCAN_SENT";
    case SessionEvent::IMAGE_COMPLETE: return "IMAGE_COMPLETE";
    case SessionEvent::IMAGE_INTERRUPTED: return "IMAGE_INTERRUPTED";
    case SessionEvent::HOME_IDLE_OBSERVED: return "HOME_IDLE_OBSERVED";
    case SessionEvent::HOME_COLD_OBSERVED: return "HOME_COLD_OBSERVED";
    case SessionEvent::CANCEL_REQUESTED: return "CANCEL_REQUESTED";
    case SessionEvent::CANCEL_RETURNING_HOME: return "CANCEL_RETURNING_HOME";
    case SessionEvent::SCAN_RESTED: return "SCAN_RESTED";
    case SessionEvent::CANCEL_RESTED: return "CANCEL_RESTED";
    case SessionEvent::ABORTED_PREPOWER: return "ABORTED_PREPOWER";
    case SessionEvent::POSITION_UNVERIFIED: return "POSITION_UNVERIFIED";
    case SessionEvent::UNCERTAIN: return "UNCERTAIN";
    case SessionEvent::LOCK_BEGIN: return "LOCK_BEGIN";
    case SessionEvent::LOCK_POWER: return "LOCK_POWER";
    case SessionEvent::LOCK_FWD_SENT: return "LOCK_FWD_SENT";
    case SessionEvent::LOCK_FWD_IDLE: return "LOCK_FWD_IDLE";
    case SessionEvent::LOCK_REV_SENT: return "LOCK_REV_SENT";
    case SessionEvent::LOCK_REV_HOME: return "LOCK_REV_HOME";
    case SessionEvent::LOCK_HOMED: return "LOCK_HOMED";
    case SessionEvent::LOCK_SHALLOW_HOMED: return "LOCK_SHALLOW_HOMED";
    case SessionEvent::LOCK_RESTED: return "LOCK_RESTED";
    case SessionEvent::LOCK_ABORTED: return "LOCK_ABORTED";
    case SessionEvent::NOTE_FEEDFSH_NOT_SEEN: return "NOTE_FEEDFSH_NOT_SEEN";
    case SessionEvent::BEGIN_RECOVERY: return "BEGIN_RECOVERY";
    case SessionEvent::RECOVERY_POWER: return "RECOVERY_POWER";
    case SessionEvent::RECOVERY_REV_SENT: return "RECOVERY_REV_SENT";
    case SessionEvent::RECOVERY_REV_HOME: return "RECOVERY_REV_HOME";
    case SessionEvent::RECOVERY_HOMED: return "RECOVERY_HOMED";
    case SessionEvent::RECOVERY_REFUSED_PREPOWER: return "RECOVERY_REFUSED_PREPOWER";
    case SessionEvent::VALIDATION_CAL_IDLE: return "VALIDATION_CAL_IDLE";
    }
    return "NONE"; // unreachable for valid values
}

} // namespace opticbook4800
#endif // BACKEND_OPTICBOOK4800_SESSION_EVENT_H
