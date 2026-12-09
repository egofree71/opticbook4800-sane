// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/**
 * @file
 * @brief Fail-closed collection of scan evidence through a read-only port.
 *
 * Uses documented GL845 counter widths and the existing Windows reference;
 * no command sequence or live libusb implementation is provided here.
 */

#include "opticbook4800_registers.h"
#include "opticbook4800_scan_observer.h"

namespace opticbook4800 {

bool ScanRegisterObserver::read_byte(std::uint8_t address, std::uint8_t& out)
{
    std::uint8_t value = 0;
    if (!reader_.read_register(address, value)) return false;
    out = value;
    return true;
}

bool ScanRegisterObserver::read_counter(std::uint8_t first, unsigned byte_count,
                                            std::uint8_t high_mask, std::uint32_t& out)
{
    // SANE 1.4.0 backend/genesys/low.cpp, sanei_genesys_read_valid_words(),
    // sanei_genesys_read_feed_steps(), sanei_genesys_read_scancnt(): the
    // HIGHEST byte is at the LOWEST register address (not little-endian).
    // GL845 high masks are 0x02 for VALIDWORD, 0x1f for FEED and 0x0f for LINE.
    // Software policy: refuse nonzero bits outside those decoded by SANE.
    std::uint32_t result = 0;
    for (unsigned i = 0; i != byte_count; ++i) {
        std::uint8_t byte = 0;
        if (!read_byte(static_cast<std::uint8_t>(first + i), byte)) return false;
        if (i == 0 && (byte & static_cast<std::uint8_t>(~high_mask)) != 0) {
            status_refusal_ = "counter reserved high bits set";
            status_refusal_register_ = first;
            status_refusal_first_ = byte;
            status_refusal_second_ = high_mask;
            return false;
        }

        result = (result << 8) | byte;
    }

    out = result;
    return true;
}

bool ScanRegisterObserver::read_motor_audit_status(MotorAuditStatus& out)
{
    out = {};
    status_refusal_ = nullptr;
    status_refusal_register_ = status_refusal_first_ = status_refusal_second_ = -1;
    MotorAuditStatus observed{};
    if (!read_byte(gl845::REG_0x01, observed.reg01) ||
        !read_byte(gl845::REG_0x02, observed.reg02) ||
        !read_byte(gl845::REG_0x40, observed.reg40) ||
        !read_byte(gl845::REG_0x41, observed.reg41))
        return false;
    if (!read_counter(gl845::REG_VALIDWORD, 4, gl845::kValidwordHighMask, observed.valid_words) ||
        !read_counter(gl845::REG_FEEDCNT, 3, gl845::kFeedCountHighMask, observed.feed_steps) ||
        !read_counter(gl845::REG_SCANCNT, 3, gl845::kScanCountHighMask, observed.scan_lines))
        return false;

    // Software policy: reject a status change while counters were sampled.
    // This is not an atomic snapshot and cannot replace device ownership.
    std::uint8_t after40 = 0;
    std::uint8_t after41 = 0;
    if (!read_byte(gl845::REG_0x40, after40) || !read_byte(gl845::REG_0x41, after41)) return false;
    if (observed.reg40 != after40 || observed.reg41 != after41) {
        // Diagnostics only: both samples were answered by the device.
        status_refusal_ = "status changed between its two samples";
        const bool reg40_changed = observed.reg40 != after40;
        status_refusal_register_ = reg40_changed ? gl845::REG_0x40 : gl845::REG_0x41;
        status_refusal_first_ = reg40_changed ? observed.reg40 : observed.reg41;
        status_refusal_second_ = reg40_changed ? after40 : after41;
        return false;
    }

    out = observed;
    return true;
}

bool ScanRegisterObserver::read_main_snapshot(const ScanPlan& plan,
                                                 MainStartSnapshot& out)
{
    out = MainStartSnapshot{};

    // Reject a fabricated/unsupported mode before even attempting a read.
    const auto mode = plan.mode;
    const auto area = plan.area;
    if (mode != MainStartMode::RGB && mode != MainStartMode::GRAY &&
        mode != MainStartMode::BINARY) return false;

    MainStartSnapshot observed;
    for (const auto& entry : plan.common) {
        std::uint8_t byte = 0;
        if (!read_byte(entry.address, byte)) return false;
        observed.add(entry.address, byte);
    }

    for (const auto& entry : plan.mode_bytes) {
        std::uint8_t byte = 0;
        if (!read_byte(entry.address, byte)) return false;
        observed.add(entry.address, byte);
    }

    if (full_platen(area)) {
        for (const auto address : kFullPlatenMainWindowFields) {
            std::uint8_t byte = 0;
            if (!read_byte(address, byte)) return false;
            observed.add(address, byte);
        }
    }

    if (area == ScanProfile::FULL_PLATEN_1200) {
        for (const auto address : kSpeed1MainFields) {
            std::uint8_t byte = 0;
            if (!read_byte(address, byte)) return false;
            observed.add(address, byte);
        }
    }

    if (plan.dynamic_speed2()) {
        std::uint8_t byte = 0;
        if (!read_byte(gl845::REG_FASTNO, byte)) return false;
        observed.add(gl845::REG_FASTNO, byte);
    }

    out = observed;
    return true;
}

bool ScanRegisterObserver::read_main_ready_snapshot(const ScanPlan& plan,
                                                         MainStartSnapshot& out)
{
    return read_main_snapshot(plan, out);
}

bool ScanRegisterObserver::read_main_start_snapshot(const ScanPlan& plan,
                                                         MainStartSnapshot& out)
{
    return read_main_snapshot(plan, out);
}

} // namespace opticbook4800
