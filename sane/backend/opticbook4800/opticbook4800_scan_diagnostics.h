// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_SCAN_DIAGNOSTICS_H
#define BACKEND_OPTICBOOK4800_SCAN_DIAGNOSTICS_H

/** @file @brief Failure diagnostics from already observed values. */
#include "opticbook4800_scan_usb_port.h"
#include "opticbook4800_afe_feedback.h"
#include <string>

namespace opticbook4800 {

/**
 * @brief The register read that failed, if any (already held by the port).
 *
 * On failure, the ordinal counts this port's single-register reads,
 * locating the failed request within the deterministic stage sequence.
 */
std::string failing_register_read(const BoundedScanUsbPort& port);

/**
 * @brief The port's last register reads, oldest first (already held).
 *
 * Incident report, printed only after a failure: when a check refuses a
 * value read from the device, that value is the last one listed.
 */
std::string recent_register_reads(const BoundedScanUsbPort& port);

/**
 * @brief The owner check that refused, from values already read; empty if
 *        no owner comparison refused.
 *
 * Incident report, printed only after a refusal: names the
 * helper, the register or status field, the expected and the observed value,
 * and tells a device value from a request without a valid answer (USB error,
 * or a port refusal such as a status that changed between its two samples).
 */
std::string owner_refusal_text(const ScanOwnerRefusal& refusal,
                               const BoundedScanUsbPort& port);

/** @brief Name of a pipeline phase, as shown in the failure diagnostics and the debug summary. */
const char* scan_phase_name(ScanPhase phase);

/**
 * @brief Already-recorded state of a failed acquisition, as log lines (no prefix).
 *
 * The calibration failure location, the USB counts and the last data-ready
 * sample are only reported when they apply to the failure.
 *
 * Diagnostics use only recorded component state; no scanner I/O is issued.
 */
std::string scan_failure_diagnostics(const ScanResult& result,
                                     const BoundedScanUsbPort& port,
                                     const Calibration& calibration,
                                     const ScanOwner& owner,
                                     const ScanSetup& setup,
                                     const RgbAfeFeedback& feedback);

/** @brief Logs (ERROR) an uncertain scan state and external recovery guidance; no hardware access. */
void print_uncertain();

/** @brief Logs (ERROR) an uncertain referencing state and external recovery guidance. */
void print_lock_uncertain();

} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_SCAN_DIAGNOSTICS_H
