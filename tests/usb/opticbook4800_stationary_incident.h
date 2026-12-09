// SPDX-License-Identifier: GPL-2.0-or-later

/** @file @brief Stationary incident fixture for recovery testing, never called by SANE. */
#pragma once
#include "../../sane/backend/opticbook4800/opticbook4800_scan_runtime.h"
namespace opticbook4800 {
/** Checks the stationary preliminary boundary without writing to the scanner. */
inline bool verify_stationary_calibration(ScanUsbTransactions& usb, ScanMotionJournal& session)
{
    try {
        TransactionsE1Link link(usb);
        for (unsigned sample = 0; sample < 3; ++sample) {
            const auto r40 = e1core::read_reg(link, 0x40);
            const auto r41 = e1core::read_reg(link, 0x41);
            ensure((r40 & 0x03) == 0 && (r41 & 0x89) == 0x80,
                   "Cannot establish stationary trial boundary");
            if (sample != 2) usb.pause_ms(50);
        }
        ensure((e1core::read_reg(link, 0x01) & 1) == 0 && e1core::read_reg(link, 0x02) == 0,
               "Cannot establish stationary trial boundary");
        ensure(session.record(SessionEvent::VALIDATION_CAL_IDLE), "Cannot record stationary boundary");
        std::cerr << "Stationary calibration boundary verified; deliberate interruption.\n";
        return true;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
    }
    return false;
}
} // namespace opticbook4800
