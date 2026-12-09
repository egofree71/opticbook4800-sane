// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_STANDBY_H
#define BACKEND_OPTICBOOK4800_STANDBY_H

/** @file @brief GPIO-only firmware standby control over the exclusive scan transport. */
#include "opticbook4800_e1_core.h"
#include "opticbook4800_reference_io.h"
#include "opticbook4800_scan_runtime.h"

namespace opticbook4800 {
namespace standby {

// Observed (USB, Windows; HARDWARE.md, Standby and wake): GPIO20 then
// GPIO19. Both low arm the approximately five-minute firmware timer.
constexpr std::uint8_t kFirst = 0x08;
constexpr std::uint8_t kSecond = 0x04;
constexpr std::uint8_t kMask = kFirst | kSecond;

/** Known stationary, configured controller; cold GPIOs are inputs. */
inline bool configured_idle(const e1core::Snapshot& snap)
{
    return e1core::matches_e1_any_feed_flag(snap) ||
           e1core::matches_rested_session(snap, e1core::RestedEnd::COMPLETED) ||
           e1core::matches_rested_session(snap, e1core::RestedEnd::CANCELLED);
}

/**
 * Change only the standby outputs of a recognized configured idle scanner.
 * Caller holds the scanner lock and has checked the session journal.
 * Verify each acknowledged write against output pin levels (not input
 * levels/latch contents). No retry/rollback on failure; no motion follows
 * a failed disarm. An already-correct value sends no writes.
 */
inline std::uint8_t set(ScanUsbTransactions& usb, const e1core::Snapshot& snap, bool armed)
{
    const auto direction = snap.get(0xa7);
    if (!configured_idle(snap) || (direction & kMask) != kMask)
        throw std::runtime_error("Standby requires recognized HOME idle with GPIO outputs configured");
    auto value = snap.get(0xa6);
    TransactionsE1Link link(usb);
    for (const auto mask : {kFirst, kSecond}) {
        const auto desired = static_cast<std::uint8_t>(armed ? value & ~mask : value | mask);
        if (desired == value) continue;
        reference_io::write_acknowledged_pair(usb, 0xa6, desired);
        const auto actual = e1core::read_reg(link, 0xa6);
        if ((actual & direction) != (desired & direction))
            throw std::runtime_error("Standby GPIO output readback mismatch");
        value = actual;
    }
    return value;
}

} // namespace standby
} // namespace opticbook4800
#endif
