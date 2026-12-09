// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/** @file @brief Report previously recorded values without issuing USB requests. */
#include "opticbook4800_scan_diagnostics.h"
#include "opticbook4800_log.h"
#include <cstdio>
#include <cstring>

namespace opticbook4800 {

std::string failing_register_read(const BoundedScanUsbPort& port)
{
    if (port.failure_register() < 0) return std::string();
    char text[200];
    std::snprintf(text, sizeof text,
                  "failing request: register read C0/04/008E index 0x%02X22 "
                  "(REG%02X), register read #%u of this port\n",
                  static_cast<unsigned>(port.failure_register()),
                  static_cast<unsigned>(port.failure_register()),
                  port.failure_register_read());
    return text;
}

std::string recent_register_reads(const BoundedScanUsbPort& port)
{
    std::string text = "last register reads (oldest first):";
    unsigned listed = 0;
    for (const auto& sample : port.recent_register_reads()) {
        if (sample.ordinal == 0) continue;
        char item[32];
        if (sample.ok)
            std::snprintf(item, sizeof item, " #%u %02X=%02X", sample.ordinal,
                          static_cast<unsigned>(sample.address),
                          static_cast<unsigned>(sample.value));
        else
            std::snprintf(item, sizeof item, " #%u %02X=FAILED", sample.ordinal,
                          static_cast<unsigned>(sample.address));
        text += item;
        ++listed;
    }

    if (listed == 0) text += " none";
    return text + "\n";
}

std::string owner_refusal_text(const ScanOwnerRefusal& refusal,
                               const BoundedScanUsbPort& port)
{
    // No owner comparison refused: the failure is reported by the port line.
    if (!refusal.check) return std::string();

    char field[96];
    if (refusal.field) std::snprintf(field, sizeof field, "%s", refusal.field);
    else std::snprintf(field, sizeof field, "REG%02X",
                       static_cast<unsigned>(refusal.address & 0xff));

    char text[480];
    if (!refusal.request_failed) {
        if (refusal.field && std::strcmp(refusal.field, diagnostics::kUnexpectedExceptionReason) == 0) {
            std::snprintf(text, sizeof text,
                          "refused check: %s: %s; not a device value, not a guard refusal\n",
                          refusal.check, refusal.field);
        } else if (refusal.expected < 0) {
            std::snprintf(text, sizeof text,
                          "refused check: %s: %s (software condition, no device value)\n",
                          refusal.check, field);
        } else if (refusal.mask != 0 && refusal.mask != 0xff) {
            std::snprintf(text, sizeof text,
                          "refused check: %s: %s: expected 0x%02X under mask 0x%02X, "
                          "observed 0x%02X (masked 0x%02X); device value, the read succeeded\n",
                          refusal.check, field, static_cast<unsigned>(refusal.expected),
                          refusal.mask, static_cast<unsigned>(refusal.observed),
                          static_cast<unsigned>(refusal.observed) & refusal.mask);
        } else {
            std::snprintf(text, sizeof text,
                          "refused check: %s: %s: expected 0x%02X, observed 0x%02X; "
                          "device value, the read succeeded\n",
                          refusal.check, field, static_cast<unsigned>(refusal.expected),
                          static_cast<unsigned>(refusal.observed));
        }

        return text;
    }

    const auto status = port.status_refusal();
    if (status.reason) {
        std::snprintf(text, sizeof text,
                      "refused check: %s: %s: no accepted value; port refusal "
                      "'%s' at REG%02X (0x%02X, then 0x%02X); every read was answered, "
                      "NOT a USB communication error\n",
                      refusal.check, field, status.reason,
                      static_cast<unsigned>(status.address & 0xff),
                      static_cast<unsigned>(status.first), static_cast<unsigned>(status.second));
    } else if (port.failure_register() >= 0) {
        std::snprintf(text, sizeof text,
                      "refused check: %s: %s: no valid answer; USB communication "
                      "error (%s, actual=%d, expected=%d)\n",
                      refusal.check, field, port.failure_reason(), port.failure_actual(),
                      port.failure_expected());
    } else {
        std::snprintf(text, sizeof text,
                      "refused check: %s: %s: request refused or failed; port: %s "
                      "(actual=%d, expected=%d)\n",
                      refusal.check, field, port.failure_reason(), port.failure_actual(),
                      port.failure_expected());
    }

    return text;
}

const char* scan_phase_name(ScanPhase phase)
{
    switch (phase) {
    case ScanPhase::NEW: return "NEW";
    case ScanPhase::VERIFY_E1: return "VERIFY_E1";
    case ScanPhase::CONFIGURE_SENSOR: return "CONFIGURE_SENSOR";
    case ScanPhase::CHECK_BEFORE_MOTION: return "CHECK_BEFORE_MOTION";
    case ScanPhase::CALIBRATE_POSITION: return "CALIBRATE_POSITION";
    case ScanPhase::PREPARE_MAIN_SCAN: return "PREPARE_MAIN_SCAN";
    case ScanPhase::CHECK_BEFORE_MAIN: return "CHECK_BEFORE_MAIN";
    case ScanPhase::VERIFY_MAIN_READY: return "VERIFY_MAIN_READY";
    case ScanPhase::START_MAIN_SCAN: return "START_MAIN_SCAN";
    case ScanPhase::VERIFY_MAIN_START: return "VERIFY_MAIN_START";
    case ScanPhase::READ_IMAGE: return "READ_IMAGE";
    case ScanPhase::FINISH_MAIN_IMAGE: return "FINISH_MAIN_IMAGE";
    case ScanPhase::VERIFY_HOME_IDLE: return "VERIFY_HOME_IDLE";
    case ScanPhase::TERMINAL: return "TERMINAL";
    }
    return "UNKNOWN";
}

std::string scan_failure_diagnostics(const ScanResult& result,
                                     const BoundedScanUsbPort& port,
                                     const Calibration& calibration,
                                     const ScanOwner& owner,
                                     const ScanSetup& setup,
                                     const RgbAfeFeedback& feedback)
{
    static const char* const calibrations[] = {
        "NEW", "PRELIMINARY", "DARK_ACTION", "DARK_READ", "DARK_SCAN_CLEAR", "DARK_UPLOAD",
        "BRIGHT_ACTION", "BRIGHT_READ", "BRIGHT_SCAN_CLEAR", "BRIGHT_UPLOAD",
        "COMPLETE", "FAILED"};
    static const char* const owners[] = {
        "NEW", "E1_VERIFIED", "SENSOR_READY", "POWERED_READY", "POSITIONED",
        "MAIN_READY", "MAIN_STARTED", "IMAGE_COMPLETE", "HOME_CONFIRMED", "FAILED"};
    static const char* const setups[] = {"NEW", "TIMING_READY", "AFE_INITIALIZED", "FAILED"};
    char text[1200];
    const auto& low = feedback.black_low();
    const auto& high = feedback.black_high();
    const auto ready = port.last_data_ready_sample();

    // The failure location of the calibration only means something once it failed.
    char calibration_text[96];
    if (calibration.phase() == CalibrationPhase::FAILED)
        std::snprintf(calibration_text, sizeof calibration_text, "FAILED at %s (line %u)",
                      calibrations[static_cast<int>(calibration.failed_at())],
                      calibration.preliminary_step());
    else
        std::snprintf(calibration_text, sizeof calibration_text, "%s",
                      calibrations[static_cast<int>(calibration.phase())]);

    // The counts are only meaningful for a USB transfer error; a guard refusal
    // leaves them at zero.
    char port_text[160];
    if (!port.failed())
        std::snprintf(port_text, sizeof port_text, "not failed");
    else if (port.failure_actual() != 0 || port.failure_expected() != 0)
        std::snprintf(port_text, sizeof port_text, "FAILED: %s (actual=%d, expected=%d)",
                      port.failure_reason(), port.failure_actual(), port.failure_expected());
    else
        std::snprintf(port_text, sizeof port_text, "FAILED: %s", port.failure_reason());

    // A data-ready sample is a calibration observation; later it is stale.
    char ready_text[80] = "";
    if (ready.observed && calibration.phase() != CalibrationPhase::COMPLETE)
        std::snprintf(ready_text, sizeof ready_text,
                      "; last data-ready sample REG41=0x%02X VALIDWORD=0x%08X",
                      static_cast<unsigned>(ready.reg41), static_cast<unsigned>(ready.valid_words));

    std::snprintf(
        text, sizeof text,
        "phase %s; calibration %s, %u starts; owner %s; setup %s\n"
        "AFE feedback next input %s; black sums low %u %u %u, high %u %u %u\n"
        "port %s%s\n",
        scan_phase_name(result.last_phase), calibration_text,
        calibration.completed_starts(), owners[static_cast<int>(owner.phase())],
        setups[static_cast<int>(setup.phase())],
        feedback.stage_name(), low[0], low[1], low[2], high[0], high[1], high[2],
        port_text, ready_text);
    return text + owner_refusal_text(owner.last_refusal(), port) +
           failing_register_read(port) + recent_register_reads(port);
}

void print_uncertain()
{
    logging::log(logging::Level::Error, "scan",
        "UNCERTAIN STATE. Nothing more will be sent. Do NOT rerun any tool.\n"
        "1. Cut the scanner power now if anything still moves or the lamp is on.\n"
        "2. Note where the carriage is; do not push it by hand.\n"
        "3. Inspect the scanner at rest. The standard backend can recover a "
        "recognized cold off-HOME state; do not retry a failed powered "
        "recovery. Use verified external HOME recovery if needed.");
}

void print_lock_uncertain()
{
    logging::log(logging::Level::Error, "lock",
        "LOCKPOSITION UNCERTAIN. Nothing more will be sent. Do NOT rerun any tool.\n"
        "1. Cut the scanner power now if anything still moves.\n"
        "2. Note where the carriage is; do not push it by hand.\n"
        "3. The origin is NOT referenced. Inspect at rest before a new scan. "
        "Use verified external HOME recovery if needed.");
}

} // namespace opticbook4800
