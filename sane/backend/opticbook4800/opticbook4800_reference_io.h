// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_REFERENCE_IO_H
#define BACKEND_OPTICBOOK4800_REFERENCE_IO_H

/** @file @brief Shared wire operations of LockPosition and HOME recovery.
 * Both callers own an exclusive transport and retain their own movement,
 * journal, register allowlist and failure policies. These primitives do
 * not decide when to energize phases, move, or accept a sensor stop.
 */
#include "opticbook4800_e1_core.h"
#include "opticbook4800_motor_tables.h"
#include "opticbook4800_registers.h"
#include "opticbook4800_usb_protocol.h"
#include "opticbook4800_usb_transport.h"

#include <cstdio>
#include <ostream>
#include <stdexcept>
#include <streambuf>
#include <string>

namespace opticbook4800 {
namespace reference_io {

/** Read-only E1 adapter on the existing exclusive transport. */
class ReadOnlyLink final : public e1core::E1Link {
public:
    explicit ReadOnlyLink(ScanUsbTransactions& usb) : usb_(usb) {}
    int control(std::uint8_t type, std::uint8_t request, std::uint16_t value,
                std::uint16_t index, unsigned char* data, std::uint16_t length,
                unsigned timeout_ms) override
    {
        if (!is_control_in(type)) return -1;
        return usb_.control_in(type, request, value, index, data, length, timeout_ms);
    }

    void pause_ms(unsigned duration_ms) override { usb_.pause_ms(duration_ms); }
private:
    ScanUsbTransactions& usb_;
};

inline void require(bool ok, const std::string& why)
{
    if (!ok) throw std::runtime_error(why);
}

/** One exact register read with marker verification; never retries. */
inline std::uint8_t read_register(ScanUsbTransactions& usb, std::uint8_t address)
{
    std::uint8_t data[2] = {0, 0};
    const int count = usb.control_in(kVendorIn, kAsicRequest, kReadValue,
                                     register_read_index(address), data, 2, kControlTimeoutMs);
    if (count != 2 || data[1] != kLinkMarker) {
        char text[16];
        std::snprintf(text, sizeof text, "REG%02X", static_cast<unsigned>(address));
        throw std::runtime_error(std::string(text) + " read failed: " +
                                 e1core::describe_register_read(count, data));
    }

    return data[0];
}

inline void expect_register(ScanUsbTransactions& usb, std::uint8_t address, std::uint8_t value)
{
    const auto actual = read_register(usb, address);
    if (actual != value) {
        char text[80];
        std::snprintf(text, sizeof text, "REG%02X: expected 0x%02X, got 0x%02X",
                      static_cast<unsigned>(address), static_cast<unsigned>(value),
                      static_cast<unsigned>(actual));
        throw std::runtime_error(text);
    }
}

/** Same pair write/acknowledgement as both referencing procedures.
 * @pre Caller has authorized the address/value and accounted for any
 * attempted motion before entering this primitive.
 */
inline void write_acknowledged_pair(ScanUsbTransactions& usb, std::uint8_t address,
                                    std::uint8_t value)
{
    const std::uint8_t pair[2] = {address, value};
    const int count = usb.control_out(kVendorOut, kAsicRequest, kRegisterWriteValue,
                                      kRegisterWriteIndex, pair, 2, kControlTimeoutMs);
    require(count == 2, "Register write USB error/short (no retry)");
    std::uint8_t ack = 0;
    const int acked = usb.control_in(kVendorIn, kCoreRequest, kReadValue,
                                      kCoreAckIndex, &ack, 1, kControlTimeoutMs);
    require(acked == 1 && ack == kLinkMarker, "Register write not acknowledged (no retry)");
}

/** One allowlisted motor table transfer with bounded completion polls.
 * The referencing/recovery timeout differs from the standard scan port's
 * upload policy; this helper is deliberately not used by that port.
 */
inline void upload_motor_table(ScanUsbTransactions& usb, std::uint32_t address,
                               const std::vector<std::uint8_t>& bytes, const char* refusal)
{
    const bool standard = (address == kMotorSlotAddresses[0] || address == kMotorSlotAddresses[1] ||
                           address == kMotorSlotAddresses[3] || address == kMotorSlotAddresses[4]) &&
                          bytes.size() == kMotorTableBytes;
    const bool prefix = address == kMotorSlotAddresses[2] && bytes.size() == kMotorPrefixBytes;
    require(standard || prefix, refusal);
    const std::uint32_t size = static_cast<std::uint32_t>(bytes.size());
    std::uint8_t header[kAhbDescriptorBytes]{};
    for (unsigned i = 0; i < 4; ++i) {
        header[i] = static_cast<std::uint8_t>(address >> (8 * i));
        header[4 + i] = static_cast<std::uint8_t>(size >> (8 * i));
    }

    require(usb.control_out(kVendorOut, kAsicRequest, kAhbTransferValue, kAhbWriteIndex,
                            header, kAhbDescriptorBytes, kControlTimeoutMs) == kAhbDescriptorBytes,
            "Ambiguous AHB header (no retry)");
    require(usb.bulk_out(kBulkOutEndpoint, bytes.data(), bytes.size(), kReferenceMotorUploadTimeoutMs) ==
                static_cast<int>(bytes.size()), "Ambiguous AHB bulk OUT (no retry)");
    for (unsigned reads = 0; reads < kAhbCompletionPolls; ++reads) {
        std::uint8_t status = 0;
        require(usb.control_in(kVendorIn, kCoreRequest, kReadValue, kCoreTransferStatusIndex,
                               &status, 1, kControlTimeoutMs) == 1, "AHB upload status read failed");
        if (status == kAhbCompleteStatus) return;
        require(status == kAhbBusyStatus, "AHB upload status invalid");
        usb.pause_ms(kAhbCompletionPollMs);
    }

    throw std::runtime_error("AHB upload status stayed busy");
}

/** Slots 0..2 use SLOW; slots 3/4 use the caller's fixed LOCK or HOME curve.
 * Allocates both full curves before uploading; generates the short slot-2
 * prefix at its transfer boundary and uploads all five slots in order.
 */
inline void load_motor_tables(ScanUsbTransactions& usb, MotorCurveKind fast, const char* refusal)
{
    const auto slow = motor_curve_bytes(motor_curve(MotorCurveKind::SLOW));
    const auto fast_table = motor_curve_bytes(motor_curve(fast));
    upload_motor_table(usb, kMotorSlotAddresses[0], slow, refusal);
    upload_motor_table(usb, kMotorSlotAddresses[1], slow, refusal);
    upload_motor_table(usb, kMotorSlotAddresses[2],
                       motor_curve_bytes(motor_curve(MotorCurveKind::SLOW), kMotorPrefixWords), refusal);
    upload_motor_table(usb, kMotorSlotAddresses[3], fast_table, refusal);
    upload_motor_table(usb, kMotorSlotAddresses[4], fast_table, refusal);
}

inline gl845::ControllerStatus read_status(ScanUsbTransactions& usb)
{
    // Keep the order of the reads and the reference-specific signature:
    // datasheet (GL845 rev. 1.02, p. 42) CHKVER is fixed to 1; DOCJAM must
    // stay 0 on this flatbed without ADF.
    constexpr gl845::RegMask kSignatureMask = gl845::REG_0x40_CHKVER | gl845::REG_0x40_DOCJAM;
    const gl845::ControllerStatus status{read_register(usb, gl845::REG_0x40),
                                          read_register(usb, gl845::REG_0x41)};
    require((status.r40 & kSignatureMask) == gl845::REG_0x40_CHKVER,
            "Unexpected GL845 status word");
    return status;
}

/** Caller selects the sample count; FEEDFSH -1 means don't care. */
inline void steady_idle(ScanUsbTransactions& usb, bool home, int feed_finished, int samples)
{
    // Software policy shared by referencing and recovery.
    constexpr unsigned kReferenceSampleMs = 100;
    for (int i = 0; i < samples; ++i) {
        const auto status = read_status(usb);
        if (status.activity_reported() || status.home_reported() != home ||
            (feed_finished >= 0 && status.feed_finished() != (feed_finished != 0))) {
            char text[128];
            std::snprintf(text, sizeof text,
                          "Idle check failed (REG40=0x%02X REG41=0x%02X, expected "
                          "HOME=%d, motor idle, FEEDFSH=%d)",
                          static_cast<unsigned>(status.r40),
                          static_cast<unsigned>(status.r41), home ? 1 : 0, feed_finished);
            throw std::runtime_error(text);
        }

        if (i + 1 != samples) usb.pause_ms(kReferenceSampleMs);
    }
}

inline void counters_zero(ScanUsbTransactions& usb)
{
    for (std::uint8_t address = gl845::REG_VALIDWORD; address <= gl845::REG_VALIDWORD_LAST; ++address)
        expect_register(usb, address, 0);
    for (std::uint8_t address = gl845::REG_FEEDCNT; address <= gl845::REG_SCANCNT_LAST; ++address)
        expect_register(usb, address, 0);
}

/**
 * @brief Read-only idle E1 verification shared by both procedures.
 *
 * Complete E1 readback, AFE preflight with the expected HOME report,
 * NODECEL/table routing and Vref extension (REGAB/AC) zero, then zero
 * counters, in this order. Throws on the first refusal; never writes.
 */
inline void expect_idle_e1_registers(ScanUsbTransactions& usb, e1core::HomeSensor home)
{
    ReadOnlyLink link(usb);
    e1core::verify_profile_readback(link);
    e1core::check_afe_preflight(link, home);
    expect_register(usb, gl845::REG_0xAB, 0x00);
    expect_register(usb, gl845::REG_0xAC, 0x00);
    counters_zero(usb);
}

/** Process-lifetime sink for snapshot diagnostics that are deliberately not logged. */
inline std::ostream& null_stream()
{
    struct NullBuffer final : std::streambuf {
        int overflow(int c) override { return c; }
    };
    static NullBuffer buffer;
    static std::ostream stream(&buffer);
    return stream;
}

} // namespace reference_io
} // namespace opticbook4800

#endif
