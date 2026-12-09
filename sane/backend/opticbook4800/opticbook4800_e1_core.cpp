// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/** @file @brief E1 preparation and recognition over a borrowed transport. */
#include "opticbook4800_log.h"
#include "opticbook4800_registers.h"
#include "opticbook4800_usb_protocol.h"
#include "opticbook4800_e1_core.h"

namespace opticbook4800 {
namespace e1core {
namespace {
template<std::size_t N>
bool matches_state(const Snapshot& snap, const std::array<Pair, N>& expected)
{
    for (const auto& pair : expected)
        if (snap.get(pair.address) != pair.value) return false;
    return true;
}

// Observed (USB, E1 sessions): before the first AFE selector write the
// controller holds the idle E1 configuration with the ADI frontend selected
// (REG04=0x22), lamp and motor phases off and SDRAM refresh programmed.
// The registers are read in this order, all before any comparison.
constexpr std::array<Pair, 9> kAfePreflightConfiguration{{
    {gl845::REG_0x01, 0x22}, {gl845::REG_0x02, 0x48}, {gl845::REG_0x04, 0x22},
    {gl845::REG_0x03, 0x00}, {gl845::REG_0x06, 0xf0}, {gl845::REG_0x0B, 0x4a},
    {gl845::REG_0xA2, 0x0f}, {gl845::REG_0x6E, 0x2d}, {gl845::REG_0x6F, 0x80}
}};

/**
 * Dynamic part of the AFE preflight: no motion, data path, high-speed move,
 * motor enable, lamp or frontend activity; power reported, SCANFSH set as in
 * every observed idle E1 snapshot (REG41=0xD8 at HOME), and the expected HOME.
 */
bool afe_preflight_idle(const gl845::ControllerStatus& status, bool home_expected)
{
    return !status.activity_reported() && !status.high_speed_flag() &&
           !status.lamp_reported() && !status.frontend_busy() &&
           status.power_reported() && status.scan_finished() &&
           status.home_reported() == home_expected;
}

/** Final REG18 and LPERIOD that a session profile leaves at rest. */
struct RestedTiming {
    std::uint8_t reg18;
    std::uint16_t line_period;
};

// Observed (USB, Windows full-size 300/600 dpi and full-platen 1200 dpi
// RGB/gray): no write restores these values before the next E1 block.
RestedTiming rested_timing(SessionProfile profile)
{
    switch (profile) {
        case SessionProfile::DPI1200: return {0x01, 0x2af8};
        case SessionProfile::DPI600: return {0x01, 0x157c};
        case SessionProfile::DPI300: break;
    }

    return {0x13, 0x0dac};
}

/** Observed: Speed2 and Speed1 lower the motor-driver Vref to 0xFA (E1: 0xFF). */
constexpr std::uint8_t kSpeed2Speed1Vref = 0xfa;
constexpr std::uint8_t kE1Vref = 0xff;

/**
 * Profile whose rested tuple the snapshot carries: Speed4 unless REG80 holds
 * the lowered Vref; then Speed1 only with its whole REG18/LPERIOD tuple.
 */
SessionProfile rested_profile(const Snapshot& snap)
{
    if (snap.get(gl845::REG_0x80) != kSpeed2Speed1Vref) return SessionProfile::DPI300;
    const auto speed1 = rested_timing(SessionProfile::DPI1200);
    const bool speed1_tuple =
        snap.get(gl845::REG_LPERIOD) == gl845::high_byte(speed1.line_period) &&
        snap.get(gl845::REG_LPERIOD_LOW) == gl845::low_byte(speed1.line_period) &&
        snap.get(0x18) == speed1.reg18;
    return speed1_tuple ? SessionProfile::DPI1200 : SessionProfile::DPI600;
}
} // namespace

bool reports_scan_or_motor_activity(const Snapshot& snap)
{
    return (snap.get(gl845::REG_0x01) & gl845::REG_0x01_SCAN) != 0 ||
           (snap.get(gl845::REG_0x02) & gl845::REG_0x02_MTRPWR) != 0 ||
           snap.status().activity_reported();
}

bool counters_zero(E1Link& link)
{
    for (std::uint8_t address = gl845::REG_VALIDWORD; address <= gl845::REG_VALIDWORD_LAST; ++address)
        if (read_reg(link, address) != 0) return false;
    for (std::uint8_t address = gl845::REG_FEEDCNT; address <= gl845::REG_SCANCNT_LAST; ++address)
        if (read_reg(link, address) != 0) return false;
    return true;
}

std::string hex8(std::uint8_t value)
{
    std::ostringstream text;
    text << "0x" << std::uppercase << std::hex << std::setfill('0')
         << std::setw(2) << static_cast<unsigned>(value);
    return text.str();
}

void print_reg(std::ostream& out, std::uint8_t address, std::uint8_t value)
{
    out << "REG" << std::hex << std::uppercase << std::setfill('0')
        << std::setw(2) << static_cast<unsigned>(address)
        << " = 0x" << std::setw(2) << static_cast<unsigned>(value)
        << std::dec << std::nouppercase << '\n';
}

void validate_profile()
{
    // Software policy: fail closed if this cold Register profile accidentally
    // acquires a scan-session feed count, a MOVE/reset command, or duplicates.
    const auto& profile = kE1RegisterProfile;
    std::array<bool, 256> seen{};
    for (const auto& pair : profile) {
        if (seen[pair.address]) throw std::runtime_error("Duplicate E1 register");
        seen[pair.address] = true;
        if (pair.address == gl845::REG_0x0E || pair.address == gl845::REG_0x0F)
            throw std::runtime_error("E1 profile contains reset/move command");
    }

    const auto check = [&](std::uint8_t reg, std::uint8_t expected) {
        if (!seen[reg]) throw std::runtime_error("Missing E1 register");
        for (const auto& pair : profile)
            if (pair.address == reg && pair.value != expected)
                throw std::runtime_error("E1 cold-profile invariant violated");
    };

    check(gl845::REG_0x01, 0x22); // SCAN=0
    check(gl845::REG_0x02, 0x48); // MTRPWR=0, AGOHOME=0
    check(gl845::REG_0x03, 0x00); // LAMPPWR=0
    check(gl845::REG_0x06, 0xf0);
    check(gl845::REG_0x0B, 0x4a);
    check(gl845::REG_FEEDL_MID, 0x00); // INI Register FEEDL=1, not StartScan FEEDL=360
    check(gl845::REG_FEEDL_LOW, 0x01);
    check(gl845::REG_0x6A, 0x04); // INI Register fast-feed count, not StartScan 0xff
    check(gl845::REG_0x6B, 0x30); // GPIO11/12 motor Vref functions
    check(gl845::REG_0x6C, 0x2d); // output latch; readback may report pin levels
    check(gl845::REG_0x6E, 0x2d); // GPIO output directions
    check(gl845::REG_0x80, 0xff); // motor driver Vref settings

    for (const auto& timing : kE1TimingReference)
        check(timing.address, timing.value);

    std::size_t total = 0;
    for (unsigned count : kChunkLengths) total += count;
    if (total != kE1RegisterPairCount)
        throw std::runtime_error("E1 register batch size mismatch");
}

std::string describe_register_read(int result, const unsigned char data[2])
{
    static const struct { int code; const char* name; } kLibusb[] = {
        {-1, "LIBUSB_ERROR_IO: transfer error"},
        {-4, "LIBUSB_ERROR_NO_DEVICE: disconnected"},
        {-6, "LIBUSB_ERROR_BUSY"},
        {-7, "LIBUSB_ERROR_TIMEOUT: no answer within 500 ms"},
        {-8, "LIBUSB_ERROR_OVERFLOW: device sent more than requested"},
        {-9, "LIBUSB_ERROR_PIPE: control request STALLed by the device"},
        {-99, "LIBUSB_ERROR_OTHER"},
    };
    std::ostringstream text;
    if (result < 0) {
        text << "USB transport error " << result;
        for (const auto& entry : kLibusb)
            if (entry.code == result) text << " (" << entry.name << ")";
    } else if (result != 2) {
        text << (result < 2 ? "short transfer: " : "unexpected length: ") << result
             << " of 2 bytes";
    } else if (data[1] != kLinkMarker) {
        text << "invalid link marker " << hex8(data[1]) << " (value byte "
             << hex8(data[0]) << "; expected marker 0x55)";
    } else {
        text << "valid";
    }

    return text.str();
}

std::uint8_t read_reg(E1Link& link, std::uint8_t address)
{
    unsigned char data[2]{};
    const int result = link.control(kVendorIn, kAsicRequest, kReadValue,
                                    register_read_index(address), data, 2, kControlTimeoutMs);

    if (result != 2 || data[1] != kLinkMarker)
        throw std::runtime_error("REG" + hex8(address).substr(2) + ": read failed: " +
                                 describe_register_read(result, data));

    return data[0];
}

Snapshot snapshot(E1Link& link, std::ostream& out, const char* label)
{
    out << label << '\n';
    Snapshot result;
    for (std::size_t i = 0; i < kBaselineRegisters.size(); ++i) {
        result.values[i] = read_reg(link, kBaselineRegisters[i]);
        print_reg(out, kBaselineRegisters[i], result.values[i]);
    }

    return result;
}

void require_idle(const Snapshot& snap, IdleBaseline baseline, HomeSensor home)
{
    const bool home_expected = home == HomeSensor::AT_HOME;
    if (reports_scan_or_motor_activity(snap) || snap.status().home_reported() != home_expected)
        throw std::runtime_error(home_expected ?
            "Controller reports scan/motor activity, motor power or non-HOME" :
            "Controller reports scan/motor activity, motor power or HOME");

    // The remaining cold bytes are compared by matches_observed_cold().
    const bool cold = baseline == IdleBaseline::COLD;
    if (cold && (snap.get(gl845::REG_0x06) != 0x00 ||
                 snap.get(gl845::REG_0x41) != (home_expected ? 0x48 : 0x40) ||
                 snap.get(gl845::REG_0x02) != 0x00 || snap.get(gl845::REG_0x0B) != 0x01 ||
                 snap.get(gl845::REG_0x6E) != 0x00 || snap.get(gl845::REG_0x6F) != 0x00))
        throw std::runtime_error("Not the observed cold power/GPIO baseline; no write sent");
}

bool matches_observed_cold(const Snapshot& snap, HomeSensor home_sensor)
{
    const bool home = home_sensor == HomeSensor::AT_HOME;

    // Off HOME (recovery only), REG41.HOMESNR and REG40.7 are clear.
    // Observed (USB, vendor recovery after initialization): REG40=70, REG41=D0.
    const std::uint8_t reg41 = home ? 0x48 : 0x40;
    const std::uint8_t reg40 = home ? 0xf0 : 0x70;
    const std::array<Pair, 21> cold{{
        {0x01, 0x00}, {0x02, 0x00}, {0x03, 0x8f}, {0x05, 0x40},
        {0x06, 0x00}, {0x0b, 0x01}, {0x16, 0x33}, {0x18, 0x10},
        {0x1d, 0x04}, {0x38, 0x2a}, {0x39, 0x30}, {0x6a, 0x00},
        {0x6b, 0x00}, {0x6e, 0x00}, {0x6f, 0x00}, {0x80, 0x00},
        {0x9d, 0x00}, {0xa7, 0x00}, {0xa9, 0x00},
        {0x40, reg40}, {0x41, reg41}
    }};
    return matches_state(snap, cold) && snap.get(gl845::REG_0xA2) == 0x00 &&
           (snap.get(gl845::REG_0xA8) & gl845::kRegA8OutputControlBits) == 0;
}

bool matches_e1_with_timing(const Snapshot& snap,
                                   std::uint8_t mode, std::uint16_t period)
{
    const std::array<Pair, 21> ready{{
        {0x01, 0x22}, {0x02, 0x48}, {0x03, 0x00}, {0x05, 0x48},
        {0x06, mode}, {0x0b, 0x4a}, {0x16, 0x3b}, {0x18, 0x10},
        {0x1d, 0x9a}, {0x38, static_cast<std::uint8_t>(period >> 8)},
        {0x39, static_cast<std::uint8_t>(period & 0xff)}, {0x6a, 0x04},
        {0x6b, 0x30}, {0x6e, 0x2d}, {0x6f, 0x80}, {0x80, 0xff},
        {0x9d, 0x04}, {0xa7, 0x8f}, {0xa9, 0x04},
        {0x40, 0xf0}, {0x41, 0xd8}
    }};
    return matches_state(snap, ready) && snap.get(gl845::REG_0xA2) == 0x0f &&
           (snap.get(gl845::REG_0xA8) & gl845::kRegA8OutputControlBits) == 0x08;
}

bool matches_observed_e1(const Snapshot& snap)
{
    return matches_e1_with_timing(snap, 0xf0, kE1LinePeriod);
}

E1State classify_snapshot(const Snapshot& snap)
{
    if (matches_observed_cold(snap)) return E1State::COLD;
    if (matches_observed_e1(snap)) return E1State::IDLE_E1;
    return E1State::UNKNOWN;
}

const char* e1_state_name(E1State state)
{
    switch (state) {
        case E1State::COLD: return "COLD";
        case E1State::IDLE_E1: return "IDLE_E1";
        case E1State::UNKNOWN: break;
    }

    return "UNKNOWN";
}

void write_chunk(E1Link& link, std::size_t start, unsigned count)
{
    std::array<unsigned char, 64> bytes{};
    for (unsigned i = 0; i < count; ++i) {
        bytes[2*i] = kE1RegisterProfile[start+i].address;
        bytes[2*i+1] = kE1RegisterProfile[start+i].value;
    }

    const unsigned short length = static_cast<unsigned short>(2 * count);
    const int result = link.control(kVendorOut, kAsicRequest, kRegisterWriteValue,
                                    kRegisterWriteIndex, bytes.data(), length, kControlTimeoutMs);
    if (result != length)
        throw std::runtime_error("E1 write error/short/uncertain: no retry; power off scanner");
}

void initialize_sdram_after_e1(E1Link& link, std::ostream& out,
                                      HomeSensor home)
{
    const bool home_expected = home == HomeSensor::AT_HOME;

    // Off HOME (recovery only), REG40.7 and HOMESNR read 0.
    // Observed (USB, vendor recovery after initialization): REG40=70, REG41=D0.
    const std::uint8_t idle40 = home_expected ? 0xf0 : 0x70;
    const std::uint8_t idle41 = home_expected ? 0xd8 : 0xd0;
    if (read_reg(link, gl845::REG_0x0B) != 0x4a || read_reg(link, gl845::REG_0xA2) != 0x00 ||
        read_reg(link, gl845::REG_0x40) != idle40 || read_reg(link, gl845::REG_0x41) != idle41)
        throw std::runtime_error("E1 SDRAM precondition mismatch; no SDRAM write sent; "
                                 "power-cycle fully before retry");

    const auto write_fixed = [&link](std::uint8_t address, std::uint8_t value) {
        unsigned char payload[2]{address, value};
        const int result = link.control(kVendorOut, kAsicRequest, kRegisterWriteValue,
                                        kRegisterWriteIndex, payload, 2, kControlTimeoutMs);
        if (result != 2)
            throw std::runtime_error("E1 SDRAM write failed/uncertain at REG" +
                                     hex8(address).substr(2) +
                                     "; no retry; power off scanner");
    };

    write_fixed(gl845::REG_0x0B, 0x42);  // ENBDRAM low; clock and size unchanged.
    if (read_reg(link, gl845::REG_0x0B) != 0x42)
        throw std::runtime_error("E1 SDRAM disable readback mismatch; power off scanner");

    write_fixed(gl845::REG_0xA2, 0x0f);  // RFHSET: Windows default 15 x 2 us.
    write_fixed(gl845::REG_0x0B, 0x4a);  // ENBDRAM rising edge.

    // Observed (USB, E1): retain the SDRAM initialization settle gap.
    constexpr unsigned kSdramSettleMs = 100;
    link.pause_ms(kSdramSettleMs);

    if (read_reg(link, gl845::REG_0xA2) != 0x0f || read_reg(link, gl845::REG_0x0B) != 0x4a ||
        read_reg(link, gl845::REG_0x40) != idle40 || read_reg(link, gl845::REG_0x41) != idle41)
        throw std::runtime_error("E1 SDRAM initialization readback/status mismatch; "
                                 "power off scanner; no retry");

    out << "E1 SDRAM: REG0B=0x42, REGA2=0x0F, REG0B=0x4A, "
           "100 ms; readback verified.\n" << std::flush;
}

void verify_profile_readback(E1Link& link)
{
    for (const auto& pair : kE1RegisterProfile) {
        if (pair.address == gl845::REG_0x0D || pair.address == gl845::REG_0x6C ||
            pair.address == gl845::REG_0x6D || pair.address == gl845::REG_0xA6) continue;

        const auto actual = read_reg(link, pair.address);
        const std::uint8_t mask = pair.address == gl845::REG_0xA8 ? gl845::kRegA8OutputControlBits
                                                                  : 0xff;
        if ((actual & mask) != (pair.value & mask))
            throw std::runtime_error("E1 readback mismatch REG" + hex8(pair.address).substr(2)
                                     + ": expected " + hex8(pair.value & mask)
                                     + ", got " + hex8(actual & mask)
                                     + " (mask " + hex8(mask)
                                     + "); power off scanner; do not retry");
    }
}

void write_profile_chunks(E1Link& link, std::ostream& out, HomeSensor home)
{
    const bool home_expected = home == HomeSensor::AT_HOME;
    std::size_t cursor = 0;
    for (std::size_t i = 0; i < kChunkLengths.size(); ++i) {
        write_chunk(link, cursor, kChunkLengths[i]);
        cursor += kChunkLengths[i];
        out << "E1 chunk " << i+1 << "/4 accepted (" << kChunkLengths[i]
            << " pairs)" << '\n' << std::flush;

        // An error aborts immediately; do not make a recovery write.
        const gl845::ControllerStatus status{read_reg(link, gl845::REG_0x40),
                                             read_reg(link, gl845::REG_0x41)};
        if (status.activity_reported() || status.home_reported() != home_expected)
            throw std::runtime_error("Motor/scan status unexpectedly changed: power off scanner");
    }

    if (cursor != kE1RegisterPairCount) throw std::logic_error("E1 chunk count mismatch");
}

void write_usb_core(E1Link& link, std::ostream& out)
{
    // Observed (USB, 300-dpi Windows sessions): the two USB-core writes
    // are one-byte control-OUTs. Their precise electrical meaning remains unknown.
    constexpr std::uint16_t kE1CoreWriteValue = 0x008c;
    constexpr std::array<unsigned short, 2> kE1CoreIndices{{0x10, 0x13}};
    constexpr unsigned char kE1CoreByte = 0x0c;
    for (const unsigned short index : kE1CoreIndices) {
        unsigned char data = kE1CoreByte;
        const int result = link.control(kVendorOut, kCoreRequest, kE1CoreWriteValue, index,
                                        &data, 1, kControlTimeoutMs);
        if (result != 1)
            throw std::runtime_error("E1 USB-core write failed/uncertain; no retry");
    }

    out << "E1 USB-core indices 0x10/0x13 written (0x0c).\n";
}

void apply_profile(E1Link& link, std::ostream& out, HomeSensor home)
{
    validate_profile();
    write_profile_chunks(link, out, home);
    write_usb_core(link, out);
    initialize_sdram_after_e1(link, out, home);

    verify_profile_readback(link);
    const auto after = snapshot(link, out, "After E1 (register readback)");
    out << "GPIO pin readback (informational, not output-latch comparison):\n";
    print_reg(out, gl845::REG_0xA6, read_reg(link, gl845::REG_0xA6));
    print_reg(out, gl845::REG_0xA8, read_reg(link, gl845::REG_0xA8));

    require_idle(after, IdleBaseline::ANY, home);
    // The initialized standby GPIOs must be driven high before any MOVE.
    if ((after.get(0xa7) & 0x0c) != 0x0c || (after.get(0xa6) & 0x0c) != 0x0c)
        throw std::runtime_error("E1 standby GPIOs not disarmed; no movement");
    if (after.get(gl845::REG_0x02) != 0x48 || after.get(gl845::REG_0x06) != 0xf0 ||
        after.get(gl845::REG_0x0B) != 0x4a || after.get(gl845::REG_0xA2) != 0x0f ||
        !after.status().power_reported())
        throw std::runtime_error("E1 critical register mismatch; power off scanner");
    out << logging::as_info
        << "E1 write/readback complete; no MOVE, SCANRESET, AHB or lamp-on command sent.\n"
           "This is a register-level result, not a motor safety validation.\n";
}

void check_afe_preflight(E1Link& link, HomeSensor home)
{
    // Eleven reads in a fixed order, all completed before any comparison.
    bool configured = true;
    for (const auto& expected : kAfePreflightConfiguration) {
        const auto value = read_reg(link, expected.address);
        configured = configured && value == expected.value;
    }

    const gl845::ControllerStatus status{read_reg(link, gl845::REG_0x40),
                                         read_reg(link, gl845::REG_0x41)};

    const bool home_expected = home == HomeSensor::AT_HOME;
    if (!configured || !afe_preflight_idle(status, home_expected))
        throw std::runtime_error(home_expected ?
            "AFE preflight failed: expected idle E1/ADI profile, lamp off, "
            "HOME reported, FEBUSY=0; no selector write sent" :
            "AFE preflight failed: expected idle E1/ADI profile, lamp off, "
            "HOME not reported (recovery), FEBUSY=0; no write sent");
}

bool matches_rested_session(const Snapshot& snap, RestedEnd end, const SessionProfile* expected)
{
    // Observed (USB, Windows full-size 600 dpi, and full-platen
    // 1200 dpi RGB and gray): Speed2 and Speed1 leave their Vref, REG18 and
    // LPERIOD (Speed1: 0x2AF8, also the E1 period). Software policy: each
    // profile is recognized only as its whole tuple; every mix is refused.
    // The recovery classifier (inspect_home_recovery) is not concerned.
    const SessionProfile profile = rested_profile(snap);
    if (expected && *expected != profile) return false;
    const RestedTiming timing = rested_timing(profile);

    // Session-written registers among the 26: E1 or final session value.
    struct Allowed { std::uint8_t address, e1, session; };
    const std::array<Allowed, 7> variable{{
        {0x06, 0xf0, 0x10}, {0x16, 0x3b, 0x23}, {0x18, 0x10, timing.reg18}, {0x1d, 0x9a, 0x84},
        {gl845::REG_LPERIOD, 0x2a, gl845::high_byte(timing.line_period)},
        {gl845::REG_LPERIOD_LOW, 0xf8, gl845::low_byte(timing.line_period)},
        {0x6a, 0x04, 0xff}
    }};
    for (const auto& item : variable) {
        const auto value = snap.get(item.address);
        if (value != item.e1 && value != item.session) return false;

        // Calibration reuse requires the exact final timing tuple.
        const bool timing_register = item.address == 0x18 || item.address == gl845::REG_LPERIOD ||
                                     item.address == gl845::REG_LPERIOD_LOW;
        if (expected && timing_register && value != item.session) return false;
    }

    // Period bytes must be a consistent pair, not a mix; after a 600-dpi
    // session (REG80=0xFA) the 600-dpi period itself.
    if ((snap.get(gl845::REG_LPERIOD) == 0x2a) != (snap.get(gl845::REG_LPERIOD_LOW) == 0xf8))
        return false;
    if (profile == SessionProfile::DPI600 &&
        (snap.get(gl845::REG_LPERIOD) != gl845::high_byte(timing.line_period) ||
         snap.get(0x18) != timing.reg18))
        return false;

    // Unchanged by the session: phases off, SCAN=0, lamp off, SDRAM, GPIO.
    const std::array<Pair, 12> fixed{{
        {0x01, 0x22}, {0x02, 0x48}, {0x03, 0x00}, {0x05, 0x48}, {0x0b, 0x4a},
        {0x6b, 0x30}, {0x6e, 0x2d}, {0x6f, 0x80}, {0x9d, 0x04},
        {0xa7, 0x8f}, {0xa9, 0x04}, {0x40, 0xf0}
    }};
    const bool vref_known = profile != SessionProfile::DPI300 || snap.get(gl845::REG_0x80) == kE1Vref;

    // REG41 at rest: power, empty buffer and HOME, FEEDFSH either way. A
    // completed scan also reports SCANFSH; a cancelled one need not.
    const bool cancelled = end == RestedEnd::CANCELLED;
    using namespace gl845;
    const auto ignored = static_cast<RegMask>(
        cancelled ? REG_0x41_FEEDFSH | REG_0x41_SCANFSH : REG_0x41_FEEDFSH);
    const auto required = static_cast<RegMask>(
        cancelled ? REG_0x41_PWRBIT | REG_0x41_BUFEMPTY | REG_0x41_HOMESNR
                  : REG_0x41_PWRBIT | REG_0x41_BUFEMPTY | REG_0x41_SCANFSH | REG_0x41_HOMESNR);

    // REGA8: output controls [6:3] only (pins [2:0]; the 600-dpi session writes 0x09).
    return matches_state(snap, fixed) && vref_known &&
           snap.get(REG_0xA2) == 0x0f &&
           (snap.get(REG_0xA8) & kRegA8OutputControlBits) == 0x08 &&
           (snap.get(REG_0x41) & ~ignored) == required;
}

bool matches_e1_any_feed_flag(const Snapshot& snap)
{
    Snapshot masked = snap;
    for (std::size_t i = 0; i < kBaselineRegisters.size(); ++i)
        if (kBaselineRegisters[i] == gl845::REG_0x41)
            masked.values[i] &= static_cast<std::uint8_t>(~gl845::REG_0x41_FEEDFSH);
    return matches_observed_e1(masked);
}

void reapply_e1_on_rested_session(E1Link& link, std::ostream& out,
                                  bool* wrote_any, RestedEnd end)
{
    if (wrote_any) *wrote_any = false;

    validate_profile();

    const auto before = snapshot(link, out, "Rested session state (raw registers)");
    require_idle(before, IdleBaseline::ANY);
    if (!matches_rested_session(before, end))
        throw std::runtime_error("Not the recognized rested session state; nothing written");

    for (std::uint8_t address = gl845::REG_VALIDWORD; address <= gl845::REG_VALIDWORD_LAST; ++address)
        if (read_reg(link, address) != 0)
            throw std::runtime_error("Image data still buffered (VALIDWORD != 0); nothing written");

    // Observed (USB, Windows): a gray or B&W session ends with REG04=0x2A
    // (FILTER=G) and the next session's INI block rewrites REG04=0x22, as
    // the E1 chunks below do. Both are rested frontend selections.
    const auto reg04 = read_reg(link, gl845::REG_0x04);
    if ((reg04 != 0x22 && reg04 != 0x2a) || (read_reg(link, gl845::REG_0x41) & gl845::REG_0x41_FEBUSY))
        throw std::runtime_error("Frontend selection/busy state not as rested; nothing written");

    out << logging::as_info << "Rested session recognized; re-applying the E1 register block "
           "(no SDRAM sequence).\n" << std::flush;

    if (wrote_any) *wrote_any = true;
    write_profile_chunks(link, out);
    write_usb_core(link, out);

    if (read_reg(link, gl845::REG_0x0B) != 0x4a || read_reg(link, gl845::REG_0xA2) != 0x0f)
        throw std::runtime_error("SDRAM configuration changed during reapplication; power off");

    unsigned char clear[2]{gl845::REG_0x0D, gl845::kClearCountersCommand};
    if (link.control(kVendorOut, kAsicRequest, kRegisterWriteValue, kRegisterWriteIndex,
                     clear, 2, kControlTimeoutMs) != 2)
        throw std::runtime_error("Counter clear write failed/uncertain; power off");

    if (!counters_zero(link))
        throw std::runtime_error("Counters not cleared after REG0D=0x07; power off");

    verify_profile_readback(link);
    const auto after = snapshot(link, out, "After warm E1 reapplication (register readback)");
    require_idle(after, IdleBaseline::ANY);

    if (!matches_e1_any_feed_flag(after))
        throw std::runtime_error("Warm reapplication did not reach the idle E1 state; power off");
    if ((after.get(0xa6) & 0x0c) != 0x0c)
        throw std::runtime_error("Warm E1 standby GPIOs not disarmed; no movement");

    check_afe_preflight(link);

    out << logging::as_info
        << "Warm E1 reapplication complete; no MOVE, SCANRESET, SDRAM or lamp-on command.\n";
}

E1Preparation ensure_e1_ready(E1Link& link, std::ostream& out,
                                     bool* wrote_any)
{
    if (wrote_any) *wrote_any = false;

    const auto before = snapshot(link, out, "Automatic E1 state inspection (raw registers)");
    require_idle(before, IdleBaseline::ANY);

    const auto state = classify_snapshot(before);

    if (state == E1State::COLD) {
        // Software policy: only the confirmed full cold state permits E1
        // writes. A partially initialized controller must never be repaired
        // by guessing or replaying an initialization block.
        require_idle(before, IdleBaseline::COLD);
        out << logging::as_info
            << "Automatic preparation: known cold state; applying E1 once.\n" << std::flush;
        if (wrote_any) *wrote_any = true;

        apply_profile(link, out);
        return E1Preparation::APPLIED_FROM_COLD;
    }

    if (state == E1State::IDLE_E1) {
        // This also checks REG04 and frontend busy status, absent from the
        // 25-register snapshot. It does not prove the external AFE is usable.
        check_afe_preflight(link);
        out << logging::as_info << "Automatic preparation: known idle E1 state; "
               "no E1 register writes needed.\n" << std::flush;
        return E1Preparation::KEPT_IDLE_E1;
    }

    throw std::runtime_error("Unknown or partial scanner state; no automatic "
                             "initialization or AFE selector write sent. "
                             "Inspect manually; do not retry automatically");
}

} // namespace e1core
} // namespace opticbook4800
