// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_REGISTERS_H
#define BACKEND_OPTICBOOK4800_REGISTERS_H

/**
 * @file
 * @brief GL845 register addresses and status bits named in the backend's checks.
 *
 * Names follow SANE 1.4.0 backend/genesys/gl846_registers.h (same layout).
 * Datasheet (GL845 rev. 1.02: register map pp. 20-22, descriptions pp. 25-43)
 * was checked for every entry; the GL845 adds BUFEMPTY (REG41 bit 6). Multi-byte fields are named by their
 * first (most significant) register. Capture-derived tables keep their
 * observed address/value bytes; these names serve the code that reads them.
 */

#include <cstdint>

namespace opticbook4800 {
namespace gl845 {

using RegAddr = std::uint8_t;
using RegMask = std::uint8_t;

constexpr RegAddr REG_0x01 = 0x01;
constexpr RegMask REG_0x01_SCAN = 0x01;          ///< Scan enable.
constexpr RegAddr REG_0x02 = 0x02;
constexpr RegMask REG_0x02_AGOHOME = 0x20;       ///< Automatic return enabled.
constexpr RegMask REG_0x02_MTRPWR = 0x10;        ///< Motor phases powered.
constexpr RegAddr REG_0x03 = 0x03;
constexpr RegMask REG_0x03_LAMPPWR = 0x10;
// Observed (USB): the scan path writes REG03 as these whole bytes, lamp
// timer and sleep fields zero.
constexpr std::uint8_t kLampOnControl = REG_0x03_LAMPPWR;
constexpr std::uint8_t kLampOffControl = 0x00;
static_assert(kLampOnControl == 0x10, "The scan path relights the lamp with REG03=0x10");
constexpr RegAddr REG_0x04 = 0x04;
constexpr RegAddr REG_0x05 = 0x05;               ///< DPIHW[7:6] and sensor options.
constexpr RegAddr REG_0x06 = 0x06;
constexpr RegAddr REG_0x0B = 0x0b;               ///< SDRAM configuration.
constexpr RegMask REG_0x0B_ENBDRAM = 0x08;
constexpr RegAddr REG_0x0D = 0x0d;               ///< Write-one commands (p. 30).
constexpr RegMask REG_0x0D_CLRMCNT = 0x04;       ///< Clear FEDCNT.
constexpr RegMask REG_0x0D_CLRDOCJM = 0x02;      ///< Clear the ADF document-jam flag.
constexpr RegMask REG_0x0D_CLRLNCNT = 0x01;      ///< Clear SCANCNT.
/** Observed (USB): REG0D=0x07 before every scan start; clears FEDCNT, jam and SCANCNT. */
constexpr std::uint8_t kClearCountersCommand =
    REG_0x0D_CLRMCNT | REG_0x0D_CLRDOCJM | REG_0x0D_CLRLNCNT;
static_assert(kClearCountersCommand == 0x07, "REG0D counter clear is the observed 0x07");
constexpr RegAddr REG_0x0E = 0x0e;               ///< SCANRESET command.
constexpr RegAddr REG_0x0F = 0x0f;               ///< MOVE/SCAN command.
constexpr RegAddr REG_0x1C = 0x1c;
constexpr RegAddr REG_0x1E = 0x1e;               ///< WDTIME[7:4], LINESEL[3:0].
constexpr RegAddr REG_0x1F = 0x1f;               ///< SCANFED, scan-position step setting.
constexpr RegAddr REG_BUFSEL = 0x20;             ///< Buffer restart condition.
constexpr RegAddr REG_STEPNO = 0x21;             ///< Scan acceleration table length.
constexpr RegAddr REG_FWDSTEP = 0x22;
constexpr RegAddr REG_BWDSTEP = 0x23;
constexpr RegAddr REG_FASTNO = 0x24;             ///< Buffer-full deceleration table length.
constexpr RegAddr REG_LINCNT = 0x25;             ///< 0x25-0x27, LINCNT[19:0] (REG25 bits 3:0).
constexpr RegAddr REG_LINCNT_MID = 0x26;
constexpr RegAddr REG_LINCNT_LOW = 0x27;
constexpr RegMask kLincntHighMask = 0x0f;        ///< LINCNT[19:16] in REG25.
constexpr RegAddr REG_DPISET = 0x2c;             ///< 0x2C-0x2D, DPISET[13:0].
constexpr RegMask kDpisetHighMask = 0x3f;        ///< DPISET[13:8] in REG2C.
constexpr RegAddr REG_DPISET_LOW = 0x2d;
constexpr RegAddr REG_STRPIXEL = 0x30;           ///< 0x30-0x31.
constexpr RegAddr REG_STRPIXEL_LOW = 0x31;
constexpr RegAddr REG_ENDPIXEL = 0x32;           ///< 0x32-0x33, exclusive.
constexpr RegAddr REG_ENDPIXEL_LOW = 0x33;
constexpr RegAddr REG_MAXWD = 0x35;              ///< 0x35-0x37, MAXWD[25:2]; 0x36-0x37 hold MAXWD[17:2].
constexpr RegAddr REG_MAXWD_MID = 0x36;
constexpr RegAddr REG_MAXWD_LOW = 0x37;
constexpr RegAddr REG_LPERIOD = 0x38;            ///< 0x38-0x39.
constexpr RegAddr REG_LPERIOD_LOW = 0x39;
constexpr RegAddr REG_FEEDL = 0x3d;              ///< 0x3D-0x3F, motor feed.
constexpr RegAddr REG_FEEDL_MID = 0x3e;
constexpr RegAddr REG_FEEDL_LOW = 0x3f;
constexpr RegAddr REG_0x40 = 0x40;
constexpr RegMask REG_0x40_CHKVER = 0x10;        ///< Fixed to 1 (p. 42).
constexpr RegMask REG_0x40_DOCJAM = 0x08;
constexpr RegMask REG_0x40_HISPDFLG = 0x04;      ///< Motor in high-speed movement.
constexpr RegMask REG_0x40_MOTMFLG = 0x02;       ///< Motor moving.
constexpr RegMask REG_0x40_DATAENB = 0x01;       ///< Scan data path active.
/** REG40 activity bits; with REG41.MOTORENB they form ControllerStatus::activity_reported(). */
constexpr RegMask kReg40ActivityBits = REG_0x40_MOTMFLG | REG_0x40_DATAENB;
constexpr RegAddr REG_0x41 = 0x41;
constexpr RegMask REG_0x41_PWRBIT = 0x80;
constexpr RegMask REG_0x41_BUFEMPTY = 0x40;
constexpr RegMask REG_0x41_FEEDFSH = 0x20;
constexpr RegMask REG_0x41_SCANFSH = 0x10;
constexpr RegMask REG_0x41_HOMESNR = 0x08;
constexpr RegMask REG_0x41_LAMPSTS = 0x04;
constexpr RegMask REG_0x41_FEBUSY = 0x02;
constexpr RegMask REG_0x41_MOTORENB = 0x01;

/** Decodes an already-read REG40/41 pair; never reads USB.
 * These are controller reports, not measurements of physical movement.
 * In particular MOTORENB is distinct from REG02.MTRPWR (phase power).
 */
struct ControllerStatus {
    std::uint8_t r40;
    std::uint8_t r41;

    bool motion_flag() const noexcept { return (r40 & REG_0x40_MOTMFLG) != 0; }
    bool data_path_active() const noexcept { return (r40 & REG_0x40_DATAENB) != 0; }
    bool high_speed_flag() const noexcept { return (r40 & REG_0x40_HISPDFLG) != 0; }
    bool motor_enabled() const noexcept { return (r41 & REG_0x41_MOTORENB) != 0; }
    bool home_reported() const noexcept { return (r41 & REG_0x41_HOMESNR) != 0; }
    bool power_reported() const noexcept { return (r41 & REG_0x41_PWRBIT) != 0; }
    bool feed_finished() const noexcept { return (r41 & REG_0x41_FEEDFSH) != 0; }
    bool scan_finished() const noexcept { return (r41 & REG_0x41_SCANFSH) != 0; }
    bool lamp_reported() const noexcept { return (r41 & REG_0x41_LAMPSTS) != 0; }
    bool buffer_empty() const noexcept { return (r41 & REG_0x41_BUFEMPTY) != 0; }
    bool frontend_busy() const noexcept { return (r41 & REG_0x41_FEBUSY) != 0; }

    /** The three activity bits checked by the motor/reference guards. */
    bool activity_reported() const noexcept {
        return motor_enabled() || motion_flag() || data_path_active();
    }
};
// Datasheet (GL845 rev. 1.02, p. 64): REGA8 = reserved, GPO36, GPOE27..25
// (directions), then the GPIO27..25 pin ports, which a read returns as levels.
constexpr RegMask kRegA8OutputControlBits = 0x78;  ///< GPO36 and GPOE27..25.
// Datasheet (GL845 rev. 1.02, register map): big-endian counters.
constexpr RegAddr REG_VALIDWORD = 0x42;          ///< 0x42-0x45, available words.
constexpr RegAddr REG_VALIDWORD_LAST = 0x45;
constexpr RegAddr REG_FEEDCNT = 0x48;            ///< 0x48-0x4A, motor steps.
constexpr RegAddr REG_SCANCNT = 0x4b;            ///< 0x4B-0x4D, finished lines.
constexpr RegAddr REG_SCANCNT_LAST = 0x4d;
// Software policy: preserve the SANE 1.4.0 GL845 decoder's high-byte
// masks (low.cpp), including VALIDWORD=0x02, not the full datasheet 0x03.
constexpr RegMask kValidwordHighMask = 0x02;
constexpr RegMask kFeedCountHighMask = 0x1f;
constexpr RegMask kScanCountHighMask = 0x0f;
constexpr RegAddr REG_0x3A = 0x3a;               ///< AFE data high.
constexpr RegAddr REG_0x3B = 0x3b;               ///< AFE data low.
constexpr RegAddr REG_0x51 = 0x51;               ///< AFE selector.
constexpr RegAddr REG_0x5A = 0x5a;
constexpr RegAddr REG_0x6A = 0x6a;               ///< Fast-feed step count.
constexpr RegAddr REG_0x6B = 0x6b;               ///< GPIO configuration.
constexpr RegAddr REG_0x6C = 0x6c;               ///< GPIO; a read returns pin levels.
constexpr RegAddr REG_0x6D = 0x6d;               ///< GPIO; a read returns pin levels.
constexpr RegAddr REG_0x6E = 0x6e;
constexpr RegAddr REG_0x6F = 0x6f;
constexpr RegAddr REG_0x80 = 0x80;               ///< Motor-driver Vref selection (observed).
constexpr RegAddr REG_0x9D = 0x9d;               ///< RAMDLY, MOTLAG, CMODE, STEPTIM.
constexpr RegAddr REG_0xA2 = 0xa2;
constexpr RegAddr REG_0xA6 = 0xa6;               ///< GPIO24..17; a read returns pin levels.
constexpr RegAddr REG_0xA8 = 0xa8;               ///< See kRegA8OutputControlBits.
constexpr RegAddr REG_0xAB = 0xab;
constexpr RegAddr REG_0xAC = 0xac;
constexpr RegAddr REG_0xF8 = 0xf8;               ///< SDRAM bank selection.

/**
 * @brief Looks up @p address in a table of {address, value} entries.
 * @return False, leaving @p value unchanged, when the table lacks the address.
 */
template <typename RegisterTable>
bool find_register_value(const RegisterTable& table, RegAddr address, std::uint8_t& value)
{
    for (const auto& entry : table) {
        if (entry.address == address) {
            value = entry.value;
            return true;
        }
    }

    return false;
}

/** Most significant byte of a 16-bit register field. */
constexpr std::uint8_t high_byte(std::uint16_t value) { return static_cast<std::uint8_t>(value >> 8); }
/** Least significant byte of a 16-bit register field. */
constexpr std::uint8_t low_byte(std::uint16_t value) { return static_cast<std::uint8_t>(value); }

} // namespace gl845
} // namespace opticbook4800

#endif
