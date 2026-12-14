// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Offline regression of the autonomous preparation and LockPosition.
 *
 * Exercises the standard runtime and synthetic GL845 with a temporary private lock.
 * No scanner can be opened; the HOME-stop kinematics are a synthetic model.
 */
#include "../../sane/backend/opticbook4800/opticbook4800_scan_runtime.h"
#include "../sane/scan_plan_fixture.h"
#include "../sane/scanner_log_events.h"
#include "../../sane/backend/opticbook4800/opticbook4800_home_recovery.h"

#include "../sane/gl845_scan_sim.h"

#include <cstdlib>
#include <fstream>
#include <functional>
#include <sstream>
#include <sys/file.h>

extern "C" {
int libusb_init(libusb_context**) { return -1; }
uint8_t libusb_get_bus_number(libusb_device*) { return 0; }
uint8_t libusb_get_device_address(libusb_device*) { return 0; }
void libusb_exit(libusb_context*) {}
ssize_t libusb_get_device_list(libusb_context*, libusb_device***) { return -1; }
void libusb_free_device_list(libusb_device**, int) {}
int libusb_get_device_descriptor(libusb_device*, libusb_device_descriptor*) { return -1; }
int libusb_open(libusb_device*, libusb_device_handle**) { return -1; }
void libusb_close(libusb_device_handle*) {}
int libusb_kernel_driver_active(libusb_device_handle*, int) { return 1; }
int libusb_claim_interface(libusb_device_handle*, int) { return -1; }
int libusb_release_interface(libusb_device_handle*, int) { return -1; }
int libusb_control_transfer(libusb_device_handle*, uint8_t, uint8_t, uint16_t, uint16_t,
                            unsigned char*, uint16_t, unsigned int) { return -1; }
int libusb_bulk_transfer(libusb_device_handle*, unsigned char, unsigned char*, int, int*,
                         unsigned int) { return -1; }
}

namespace {

using namespace opticbook4800;

// Capture-backed motion constants (docs/SAFETY.md, LockPosition and HOME
// recovery). A change must be a deliberate, reviewed decision.
static_assert(kLockForwardQuarterSteps == 2400, "LockPosition forward travel changed");
static_assert(kLockReverseQuarterSteps == kLockForwardQuarterSteps,
              "LockPosition reverse travel must equal the forward travel");
static_assert(kLockReverseRamp == 0x31, "LockPosition reverse ramp changed");
static_assert(kLockReverseFeedl + 8u * kLockReverseRamp == kLockReverseQuarterSteps,
              "LockPosition FEEDL and ramp no longer add up to the travel");
static_assert(kWindowsLockReverseQuarterSteps == 16800, "Windows LockPosition reference changed");
static_assert(kWindowsEnsureHomeSteps == 31200, "Windows HOME recovery bound changed");
using gl845sim::Gl845Sim;
using gl845sim::MemoryJournal;
using gl845sim::check;

/** Rest position behind the HOME edge after an automatic return (model). */
constexpr long kParkedBehindEdge = -262;
/** E1 tool transfers without the 0x20 read: 4 chunks + 3 SDRAM writes. */
constexpr unsigned kE1UnackedTransfers = 7;

struct SimClock final : LockPositionClock {
    explicit SimClock(const Gl845Sim& device) : sim(device) {}
    std::uint64_t now_ms() override { return sim.elapsed_ms; }
    const Gl845Sim& sim;
};

std::string make_directory(const std::string& root, const std::string& name)
{
    const std::string path = root + "/" + name;
    check(::mkdir(path.c_str(), 0700) == 0, "Cannot create a test directory");
    return path;
}

bool contains_in_order(const std::vector<std::string>& haystack,
                       const std::vector<std::string>& needles)
{
    std::size_t cursor = 0;
    for (const auto& item : haystack)
        if (cursor < needles.size() && item == needles[cursor]) ++cursor;
    return cursor == needles.size();
}

/** Only the register-changing traffic, ignoring reads and uploads. */
std::vector<std::string> writes_only(const std::vector<std::string>& log)
{
    std::vector<std::string> result;
    for (const auto& line : log)
        if (line.compare(0, 2, "W ") == 0 || line.compare(0, 5, "START") == 0 ||
            line.compare(0, 3, "UP ") == 0 || line.compare(0, 4, "CORE") == 0 ||
            line.compare(0, 4, "READ") == 0 || line.compare(0, 4, "AFE ") == 0 ||
            line.compare(0, 4, "AUTO") == 0)
            result.push_back(line);
    return result;
}

std::ostringstream& quiet()
{
    static std::ostringstream sink;
    sink.str("");
    return sink;
}

LockPositionReport run_lock(Gl845Sim& sim, MemoryJournal& journal)
{
    SimClock clock(sim);
    LockPosition lock(sim, journal, clock, quiet());
    return lock.run();
}

// Observed (USB, Windows full-area 300-dpi RGB):
// the LockPosition forward block. REG03 is not part of it (lamp toggles
// precede it and leave REG03=0x10).
const std::uint8_t kWindowsForwardBlock[][2] = {
    {0x01, 0x22}, {0x02, 0x18}, {0x04, 0x22}, {0x05, 0x48}, {0x06, 0xf0}, {0x08, 0x00},
    {0x09, 0x00}, {0x0a, 0x00}, {0x0b, 0x4a}, {0x0d, 0x00}, {0x10, 0x00}, {0x11, 0x00},
    {0x12, 0x00}, {0x13, 0x00}, {0x14, 0x00}, {0x15, 0x00}, {0x16, 0x3b}, {0x17, 0x0c},
    {0x18, 0x10}, {0x19, 0x2a}, {0x1a, 0x30}, {0x1b, 0x00}, {0x1c, 0x00}, {0x1d, 0x9a},
    {0x1e, 0x10}, {0x1f, 0x01}, {0x20, 0x10}, {0x21, 0x04}, {0x22, 0x01}, {0x23, 0x01},
    {0x24, 0x04}, {0x25, 0x00}, {0x26, 0x00}, {0x27, 0x00}, {0x2c, 0x02}, {0x2d, 0x58},
    {0x2e, 0x80}, {0x2f, 0x80}, {0x30, 0x00}, {0x31, 0x14}, {0x32, 0x27}, {0x33, 0xec},
    {0x34, 0x3c}, {0x35, 0x00}, {0x36, 0x40}, {0x37, 0x00}, {0x38, 0x2a}, {0x39, 0xf8},
    {0x3d, 0x00}, {0x3e, 0x01}, {0x3f, 0x68}, {0x52, 0x01}, {0x53, 0x04}, {0x54, 0x06},
    {0x55, 0x09}, {0x56, 0x0c}, {0x57, 0x0f}, {0x58, 0x21}, {0x59, 0x00}, {0x5a, 0x40},
    {0x5e, 0x1f}, {0x5f, 0x01}, {0x67, 0x7f}, {0x68, 0x7f}, {0x69, 0x01}, {0x6a, 0xff},
    {0x6b, 0x30}, {0x6c, 0x2d}, {0x6d, 0x80}, {0x6e, 0x2d}, {0x6f, 0x80}, {0x70, 0x07},
    {0x71, 0x08}, {0x72, 0x08}, {0x73, 0x09}, {0x74, 0x00}, {0x75, 0x00}, {0x76, 0x00},
    {0x77, 0x00}, {0x78, 0x00}, {0x79, 0xff}, {0x7a, 0x00}, {0x7b, 0x00}, {0x7c, 0x00},
    {0x7d, 0x00}, {0x7e, 0x00}, {0x7f, 0x00}, {0x80, 0xff}, {0x81, 0x00}, {0x82, 0x00},
    {0x83, 0x00}, {0x84, 0x00}, {0x85, 0x00}, {0x86, 0x00}, {0x87, 0x00}, {0x9d, 0x04},
    {0xa6, 0x0c}, {0xa7, 0x8f}, {0xa8, 0x08}, {0xa9, 0x04}, {0x60, 0x20}, {0x63, 0x20},
};
// Observed (USB, same Windows acquisition): the reverse batch.
const std::uint8_t kWindowsReverseBatch[][2] = {
    {0x02, 0x1c}, {0x3d, 0x00}, {0x3e, 0x39}, {0x3f, 0xa8}, {0x38, 0x2a}, {0x39, 0xf8},
    {0x1c, 0x00}, {0x10, 0x00}, {0x11, 0x00}, {0x12, 0x00}, {0x13, 0x00}, {0x14, 0x00},
    {0x15, 0x00}, {0x6a, 0xff},
};


/**
 * Forwards to the simulator and timestamps (simulated ms) every register
 * write pair, REG41 status read and pause. Synthetic: the simulated clock
 * advances only with pauses, so the times are lower bounds of real ones.
 */
struct Recorder final : ScanUsbTransactions {
    struct Event { std::uint64_t ms; std::string text; };
    Gl845Sim& s;
    std::vector<Event> events;
    explicit Recorder(Gl845Sim& device) : s(device) {}
    int control_in(std::uint8_t t, std::uint8_t r, std::uint16_t v, std::uint16_t i,
                   std::uint8_t* d, unsigned l, unsigned to) override
    {
        if (r == 0x04 && v == 0x008e && i == 0x4122) events.push_back({s.elapsed_ms, "R41"});
        return s.control_in(t, r, v, i, d, l, to);
    }
    /// Simulated host/USB delay added just before the first relight that
    /// follows a lamp-off (synthetic stall extending the dark interval).
    std::uint64_t relight_delay_ms = 0;
    bool lamp_was_on = false, lamp_off_seen = false, delayed = false;
    int control_out(std::uint8_t t, std::uint8_t r, std::uint16_t v, std::uint16_t i,
                    const std::uint8_t* d, unsigned l, unsigned to) override
    {
        if (r == 0x04 && v == 0x0083)
            for (unsigned k = 0; k + 1 < l; k += 2) {
                if (d[k] != 0x03) continue;
                if (d[k + 1] == 0x00 && lamp_was_on) lamp_off_seen = true;
                if (d[k + 1] == 0x10) {
                    if (lamp_off_seen && !delayed) {
                        s.elapsed_ms += relight_delay_ms;
                        delayed = true;
                    }
                    lamp_was_on = true;
                }
            }
        if (r == 0x04 && v == 0x0083)
            for (unsigned k = 0; k + 1 < l; k += 2) {
                char text[16];
                std::snprintf(text, sizeof text, "W %02x=%02x", d[k], d[k + 1]);
                events.push_back({s.elapsed_ms, text});
            }
        return s.control_out(t, r, v, i, d, l, to);
    }
    int bulk_in(std::uint8_t e, std::uint8_t* d, std::size_t l, unsigned to) override
    { return s.bulk_in(e, d, l, to); }
    int bulk_out(std::uint8_t e, const std::uint8_t* d, std::size_t l, unsigned to) override
    { return s.bulk_out(e, d, l, to); }
    void pause_ms(unsigned ms) override
    {
        events.push_back({s.elapsed_ms, "P " + std::to_string(ms)});
        s.pause_ms(ms);
    }
    /** Index of the first event equal to @p text at or after @p from, or -1. */
    long find(const std::string& text, std::size_t from = 0) const
    {
        for (std::size_t k = from; k < events.size(); ++k)
            if (events[k].text == text) return static_cast<long>(k);
        return -1;
    }
};

void test_lock_sequence()
{
    Gl845Sim sim;
    sim.position = kParkedBehindEdge;
    MemoryJournal journal;
    const auto report = run_lock(sim, journal);
    check(report.outcome == LockPositionOutcome::HOMED, report.reason.c_str());
    check(sim.hazards.empty() && sim.moves == 2 && sim.lock_feeds == 2 &&
          report.move_commands == 2, "LockPosition action count or model hazard");

    // Exact host order: lamp, phase power, forward feed, five tables,
    // REG0F, reverse feed, REG0F, E1 restoration, CLRMCNT. Nothing else.
    const std::vector<std::string> expected = {
        "W 03=10", "W 02=18", "W 3d=00", "W 3e=01", "W 3f=68", "W 6a=ff",
        "UP 10000000 2048", "UP 10004000 2048", "UP 10008000 512",
        "UP 1000c000 2048", "UP 10010000 2048", "W 0f=01", "START lock forward",
        "W 02=1c", "W 3d=00", "W 3e=07", "W 3f=d8", "W 6a=31", "W 0f=01",
        "START lock reverse",
        "W 02=48", "W 3d=00", "W 3e=00", "W 3f=01", "W 6a=04", "W 03=00", "W 0d=04"};
    check(writes_only(sim.log) == expected, "LockPosition host sequence differs");
    check(journal.events == std::vector<std::string>({
              "LOCK_BEGIN", "LOCK_POWER", "LOCK_FWD_SENT", "LOCK_FWD_IDLE",
              "LOCK_REV_SENT", "LOCK_REV_HOME", "LOCK_HOMED"}),
          "LockPosition journal sequence differs");

    // Windows conformity at both REG0F: every register of the captured
    // forward block, then of the reverse batch, has the Windows value,
    // except the documented reverse feed: equal length, short ramp
    // (REG3E/3F/6A = 07/D8/31 instead of 39/A8/FF).
    check(sim.regs_at_move.size() == 2, "Register images at REG0F missing");
    const auto& fwd = sim.regs_at_move[0];
    for (const auto& pair : kWindowsForwardBlock)
        check(fwd[pair[0]] == pair[1], "Forward register differs from Windows");
    check(fwd[0x03] == 0x10, "Lamp not on for the forward move (Windows REG03=0x10)");
    const auto& rev = sim.regs_at_move[1];
    for (const auto& pair : kWindowsReverseBatch) {
        if (pair[0] == 0x3e) { check(rev[0x3e] == 0x07, "Reverse FEEDL high"); continue; }
        if (pair[0] == 0x3f) { check(rev[0x3f] == 0xd8, "Reverse FEEDL low"); continue; }
        if (pair[0] == 0x6a) { check(rev[0x6a] == 0x31, "Reverse ramp"); continue; }
        check(rev[pair[0]] == pair[1], "Reverse register differs from Windows");
    }
    for (const auto& pair : kWindowsForwardBlock) {
        bool overridden = false;
        for (const auto& changed : kWindowsReverseBatch)
            overridden = overridden || changed[0] == pair[0];
        if (!overridden)
            check(rev[pair[0]] == pair[1], "Reverse kept-register differs from Windows");
    }
    // Slots 3/4: the LOCK curve, byte-identical to Windows (checked
    // against observed USB uploads; see docs/VALIDATION.md); slots 0-2 SLOW.
    const auto lock = motor_curve_bytes(motor_curve(MotorCurveKind::LOCK));
    const auto slow = motor_curve_bytes(motor_curve(MotorCurveKind::SLOW));
    check(sim.uploads.size() == 5 && sim.uploads[3].bytes == lock &&
          sim.uploads[4].bytes == lock && sim.uploads[0].bytes == slow &&
          sim.uploads[1].bytes == slow, "LockPosition tables differ");

    // Sensor-stop evidence and resulting origin.
    check(report.forward_release_ms >= 15 && report.forward_release_ms <= 405 &&
          report.reverse_home_ms >= 400 && report.reverse_home_ms <= 1200 &&
          report.reverse_idle_ms - report.reverse_home_ms <= 45 &&
          (report.reverse_final_reg41 & 0x28) == 0x08 && !report.home_while_moving,
          "Sensor-stop evidence not as required");
    // Model: up to one 1-ms tick (6 steps) plus the 30-step stop past the edge.
    check(sim.position <= 0 && sim.position >= -40, "Synthetic origin not at the HOME edge");
    check(sim.lock_min_position >= kParkedBehindEdge,
          "Carriage went behind its starting rest position");
    check(sim.regs[0x02] == 0x48 && sim.regs[0x03] == 0x00 && sim.regs[0x3e] == 0x00 &&
          sim.regs[0x3f] == 0x01 && sim.regs[0x6a] == 0x04,
          "E1 values not restored after LockPosition");
}

struct FaultCase {
    const char* name;
    std::function<void(Gl845Sim&, MemoryJournal&)> setup;
    LockPositionOutcome outcome;
    unsigned moves;
};

void test_lock_faults()
{
    const std::vector<FaultCase> cases = {
        {"journal refuses LOCK_BEGIN", [](Gl845Sim&, MemoryJournal& j) { j.refuse = "LOCK_BEGIN"; },
         LockPositionOutcome::REFUSED_PREPOWER, 0},
        {"journal refuses LOCK_POWER", [](Gl845Sim&, MemoryJournal& j) { j.refuse = "LOCK_POWER"; },
         LockPositionOutcome::ABORTED_LAMP, 0},
        {"journal refuses LOCK_FWD_SENT", [](Gl845Sim&, MemoryJournal& j) { j.refuse = "LOCK_FWD_SENT"; },
         LockPositionOutcome::UNCERTAIN, 0},
        {"journal refuses LOCK_REV_SENT", [](Gl845Sim&, MemoryJournal& j) { j.refuse = "LOCK_REV_SENT"; },
         LockPositionOutcome::UNCERTAIN, 1},
        {"off HOME at start", [](Gl845Sim& s, MemoryJournal&) { s.position = 25; },
         LockPositionOutcome::REFUSED_PREPOWER, 0},
        {"HOME sensor absent from start", [](Gl845Sim& s, MemoryJournal&) { s.hide_home_after_moves = 0; s.moves = 1; },
         LockPositionOutcome::REFUSED_PREPOWER, 0},
        {"not the E1 state", [](Gl845Sim& s, MemoryJournal&) { s.regs[0x06] = 0x10; },
         LockPositionOutcome::REFUSED_PREPOWER, 0},
        {"invalid read marker", [](Gl845Sim& s, MemoryJournal&) { s.bad_marker = true; },
         LockPositionOutcome::REFUSED_PREPOWER, 0},
        {"lost ack on lamp", [](Gl845Sim& s, MemoryJournal&) { s.fail_ack_after = 0; },
         LockPositionOutcome::ABORTED_LAMP, 0},
        {"lost ack on phase power", [](Gl845Sim& s, MemoryJournal&) { s.fail_ack_after = 1; },
         LockPositionOutcome::UNCERTAIN, 0},
        {"lost ack on forward REG0F", [](Gl845Sim& s, MemoryJournal&) { s.fail_ack_after = 6; },
         LockPositionOutcome::UNCERTAIN, 1},
        {"lost ack on reverse REG0F", [](Gl845Sim& s, MemoryJournal&) { s.fail_ack_after = 12; },
         LockPositionOutcome::UNCERTAIN, 2},
        {"table upload fails", [](Gl845Sim& s, MemoryJournal&) { s.fail_upload_after = 3; },
         LockPositionOutcome::UNCERTAIN, 0},
        {"forward never starts", [](Gl845Sim& s, MemoryJournal&) { s.motor_never_starts = true; },
         LockPositionOutcome::UNCERTAIN, 1},
        {"forward never ends", [](Gl845Sim& s, MemoryJournal&) { s.feed_never_ends = true; },
         LockPositionOutcome::UNCERTAIN, 1},
        {"HOME stop not performed", [](Gl845Sim& s, MemoryJournal&) { s.home_stop_broken = true; },
         LockPositionOutcome::UNCERTAIN, 2},
        {"HOME sensor lost before reverse", [](Gl845Sim& s, MemoryJournal&) { s.hide_home_after_moves = 1; },
         LockPositionOutcome::UNCERTAIN, 2},
        {"late stop after HOME", [](Gl845Sim& s, MemoryJournal&) { s.home_stop_delay_ms = 80; },
         LockPositionOutcome::UNCERTAIN, 2},
        {"incomplete stop (motor flag stays)", [](Gl845Sim& s, MemoryJournal&) { s.incomplete_stop = true; },
         LockPositionOutcome::UNCERTAIN, 2},
        {"lamp write not taken", [](Gl845Sim& s, MemoryJournal&) { s.ignore_writes_to = 0x03; },
         LockPositionOutcome::ABORTED_LAMP, 0},
        {"feed write not taken", [](Gl845Sim& s, MemoryJournal&) { s.ignore_writes_to = 0x6a; },
         LockPositionOutcome::UNCERTAIN, 0},
    };
    for (const auto& item : cases) {
        Gl845Sim sim;
        sim.position = kParkedBehindEdge;
        MemoryJournal journal;
        item.setup(sim, journal);
        const unsigned outs_before = sim.control_outs;
        const auto report = run_lock(sim, journal);
        if (report.outcome != item.outcome || report.move_commands != item.moves) {
            std::fprintf(stderr, "case '%s': outcome %s, moves %u, stage '%s': %s\n",
                         item.name, lock_outcome_name(report.outcome),
                         report.move_commands, report.stage.c_str(), report.reason.c_str());
            check(false, "LockPosition fault case mishandled");
        }
        // Read-only refusals send nothing; nothing may follow a failure.
        if (item.outcome == LockPositionOutcome::REFUSED_PREPOWER)
            check(sim.control_outs == outs_before && !journal.has("LOCK_POWER"),
                  "Read-only refusal sent a write");
        check(!journal.has("LOCK_HOMED"), "Failure journaled as referenced");
        check(report.move_commands < 2 || journal.has("LOCK_REV_SENT"),
              "Reverse REG0F without its journal entry");
        check(item.outcome != LockPositionOutcome::UNCERTAIN || journal.has("LOCK_POWER") ||
              std::string(item.name).find("LOCK_POWER") != std::string::npos,
              "UNCERTAIN without phase power");
        check(sim.moves == report.move_commands || item.moves == 0,
              "Simulator and tool REG0F counts differ");
        // Intrinsic bound, whatever the failure: never behind the start.
        check(sim.lock_min_position >= kParkedBehindEdge,
              "Carriage commanded behind its starting rest position");
        if (std::string(item.name) == "HOME stop not performed" ||
            std::string(item.name) == "HOME sensor lost before reverse") {
            // Count-terminated: back exactly at the start, like Linux T2.
            check(sim.position == kParkedBehindEdge && sim.lock_min_position == kParkedBehindEdge,
                  "Count-terminated reverse did not end at its start");
            check(std::string(item.name) != "HOME stop not performed" || report.home_while_moving,
                  "No alert for HOME reached while moving");
        }
    }
}

void test_restoration_failure_is_uncertain()
{
    // A write that does not take effect after the moves (REG3F restore).
    Gl845Sim sim;
    sim.position = kParkedBehindEdge;
    MemoryJournal journal;
    // Ignore only the restoring REG3E write: arm after the reverse.
    struct Arm final : ScanUsbTransactions {
        Gl845Sim& s;
        explicit Arm(Gl845Sim& device) : s(device) {}
        int control_in(std::uint8_t t, std::uint8_t r, std::uint16_t v, std::uint16_t i,
                       std::uint8_t* d, unsigned l, unsigned to) override
        { return s.control_in(t, r, v, i, d, l, to); }
        int control_out(std::uint8_t t, std::uint8_t r, std::uint16_t v, std::uint16_t i,
                        const std::uint8_t* d, unsigned l, unsigned to) override
        {
            if (s.moves == 2) s.ignore_writes_to = 0x3e;
            return s.control_out(t, r, v, i, d, l, to);
        }
        int bulk_in(std::uint8_t e, std::uint8_t* d, std::size_t l, unsigned to) override
        { return s.bulk_in(e, d, l, to); }
        int bulk_out(std::uint8_t e, const std::uint8_t* d, std::size_t l, unsigned to) override
        { return s.bulk_out(e, d, l, to); }
        void pause_ms(unsigned ms) override { s.pause_ms(ms); }
    } armed(sim);
    SimClock clock(sim);
    LockPosition lock(armed, journal, clock, quiet());
    const auto report = lock.run();
    check(report.outcome == LockPositionOutcome::UNCERTAIN && report.move_commands == 2 &&
          journal.has("LOCK_REV_HOME") && !journal.has("LOCK_HOMED"),
          "Restoration readback failure not UNCERTAIN");
}

void test_second_lock_from_sensor_stop_is_bounded()
{
    // Bypassing the tool's guard on purpose: from the sensor-stop rest the
    // edge is met during deceleration; the move must end by count at its
    // own start, never behind it, and be reported UNCERTAIN.
    Gl845Sim sim;
    sim.position = kParkedBehindEdge;
    MemoryJournal first;
    check(run_lock(sim, first).outcome == LockPositionOutcome::HOMED, "First run failed");
    const long origin = sim.position;
    sim.lock_min_position = origin;
    sim.moves = 0;
    sim.regs_at_move.clear();
    MemoryJournal second;
    const auto report = run_lock(sim, second);
    check(report.outcome == LockPositionOutcome::UNCERTAIN &&
          report.reverse_idle_ms - report.reverse_home_ms > 45 &&
          sim.position == origin && sim.lock_min_position >= origin,
          "Second LockPosition from the sensor stop not bounded/UNCERTAIN");
    // Observed Linux physical signature: early forward release, FEEDFSH before
    // HOME in the reverse, count end; the reason names the count end first.
    check(report.shallow_start && report.forward_release_ms < 115 &&
          report.reverse_feed_finished_ms >= 0 &&
          report.reverse_feed_finished_ms < report.reverse_home_ms &&
          report.reason.find("Reverse ended by its count, not on the sensor") == 0,
          "Count-terminated reverse not named as such");
}

void test_park_depth_sweep()
{
    // The real distance d between the rest position and the HOME edge is
    // known only approximately (T2 timing ~250-350, RESEARCH model 247-390).
    // In the model: referenced when the edge lies in the constant-speed span
    // (d > 196 + braking), otherwise count end AT the start. Never behind it.
    for (const long depth : {40L, 120L, 190L, 230L, 250L, 300L, 390L, 600L}) {
        Gl845Sim sim;
        sim.position = -depth;
        sim.lock_min_position = -depth;
        MemoryJournal journal;
        const auto report = run_lock(sim, journal);
        std::fprintf(stderr, "[sweep] d=%ld outcome=%s forward release %d ms; reverse "
                             "FEEDFSH %d ms HOME %d ms idle %d ms final=%ld min=%ld\n", depth,
                     lock_outcome_name(report.outcome), report.forward_release_ms,
                     report.reverse_feed_finished_ms, report.reverse_home_ms,
                     report.reverse_idle_ms, sim.position, sim.lock_min_position);
        check(sim.lock_min_position >= -depth, "Sweep: commanded behind the start");
        if (depth <= 190)
            check(report.outcome == LockPositionOutcome::UNCERTAIN && sim.position == -depth &&
                  report.shallow_start &&
                  report.reason.find("Reverse ended by its count") == 0,
                  "Sweep: shallow park not count-terminated at its start");
        if (depth >= 250)
            check(report.outcome == LockPositionOutcome::HOMED && !report.shallow_start,
                  "Sweep: deep park not referenced");
    }
}

void test_single_use_and_gate_constants()
{
    Gl845Sim sim;
    sim.position = kParkedBehindEdge;
    MemoryJournal journal;
    SimClock clock(sim);
    LockPosition lock(sim, journal, clock, quiet());
    check(lock.run().outcome == LockPositionOutcome::HOMED, "First run failed");
    const auto second = lock.run();
    check(second.outcome == LockPositionOutcome::REFUSED_PREPOWER && sim.moves == 2,
          "A LockPosition instance ran twice");
    check(kLockReverseQuarterSteps == kLockForwardQuarterSteps &&
          kLockReverseFeedl + 8u * kLockReverseRamp == kLockForwardQuarterSteps &&
          kLockReverseRamp == 0x31 && kLockReverseFeedl == 0x7d8,
          "Reverse bound changed");
}


// Preparation timing. Observed (USB, Windows RGB 300 dpi):
// REG0F follows REG02=0x18 by 7 ms. Keep a fresh HOME/idle sample
// after phase power and immediately before the forward; no fixed delays
// while already idle. The post-motion stability confirmations remain.
void test_lock_timing_and_lamp_time()
{
    Gl845Sim sim;
    sim.position = kParkedBehindEdge;
    MemoryJournal journal;
    Recorder usb(sim);
    SimClock clock(sim);
    LockPosition lock(usb, journal, clock, quiet());
    const auto report = lock.run();
    check(report.outcome == LockPositionOutcome::HOMED, report.reason.c_str());
    const long power = usb.find("W 02=18");
    const long forward = usb.find("W 0f=01");
    check(power >= 0 && forward > power, "Phase power or forward REG0F missing");
    unsigned samples = 0;
    for (long k = power; k < forward; ++k) samples += usb.events[k].text == "R41";
    check(samples >= 2, "Powered HOME/idle checks before the forward were dropped");
    const auto powered_ms = usb.events[forward].ms - usb.events[power].ms;
    check(powered_ms < 200,
          "Unexpected wait between phase power and the forward REG0F");
    const long on = usb.find("W 03=10");
    const long off = usb.find("W 03=00");
    check(on >= 0 && off > forward, "Lamp writes missing");
    check(report.lamp_lit_ms == static_cast<int>(usb.events[off].ms - usb.events[on].ms) &&
          report.lamp_off_at_ms == usb.events[off].ms && report.lamp_lit_ms > 0,
          "LockPosition lamp time not reported from its lamp writes");

    // No lamp time before the restoration's lamp-off: failure report keeps -1.
    Gl845Sim failing;
    failing.position = kParkedBehindEdge;
    failing.motor_never_starts = true;
    MemoryJournal j2;
    const auto failed = run_lock(failing, j2);
    check(failed.outcome == LockPositionOutcome::UNCERTAIN && failed.lamp_lit_ms == -1,
          "Failed LockPosition reported a lamp time");
}

void test_cached_calibration(const std::string& root)
{
    const struct Case {
        const char* name;
        ScanProfile area;
        MainStartMode mode;
        unsigned feedl;
    } cases[] = {
        {"cache-rgb100", ScanProfile::FULL_PLATEN_100, MainStartMode::RGB, 0x300},
        {"cache-gray100", ScanProfile::FULL_PLATEN_100, MainStartMode::GRAY, 0x330},
        {"cache-rgb300", ScanProfile::FULL_PLATEN_300, MainStartMode::RGB, 0x300},
        {"cache-gray300", ScanProfile::FULL_PLATEN_300, MainStartMode::GRAY, 0x330},
        {"cache-rgb600", ScanProfile::FULL_PLATEN_600, MainStartMode::RGB, 0x3f8},
        {"cache-gray600", ScanProfile::FULL_PLATEN_600, MainStartMode::GRAY, 0x428},
        {"cache-rgb1200", ScanProfile::FULL_PLATEN_1200, MainStartMode::RGB, 0x420},
        {"cache-gray1200", ScanProfile::FULL_PLATEN_1200, MainStartMode::GRAY, 0x44c},
    };
    for (const auto& item : cases) {
        const auto path = make_directory(root, item.name);
        ScanJournal::SessionState state;
        Gl845Sim sim;
        sim.set_cold_state();
        sim.position = kParkedBehindEdge;
        sim.unacked_write_budget = kE1UnackedTransfers;
        sim.agohome_park_depth = kParkedBehindEdge < 0 ? -kParkedBehindEdge : kParkedBehindEdge;
        SimClock clock(sim);
        CalibrationResult result;
        {
            ScanJournal journal(path.c_str(), state, false, true);
            MemoryOutput output;
            check(acquire_scan(journal, sim, output, fixture_scan_plan(item.area, item.mode), ScanReferencing(&clock), nullptr, nullptr, nullptr, &result) == 0 &&
                  result.area == item.area && result.mode == item.mode &&
                  !result.shading.bulk_bytes.empty(), "Fresh calibration was not retained");
        }
        const auto final_afe = sim.afe;
        const auto first_log = sim.log.size();
        const auto first_moves = sim.moves;
        const auto first_reads = sim.ahb_reads;
        const auto first_uploads = sim.uploads.size();
        sim.unacked_write_budget = 5; // warm E1
        {
            ScanJournal journal(path.c_str(), state, false, true);
            MemoryOutput output;
            bool published = false;
            const auto observer = [&] {
                const int fd = ::open((path + "/scanner.lock").c_str(), O_RDWR | O_CLOEXEC);
                check(fd >= 0, "Publication lock fixture unavailable");
                const bool held = ::flock(fd, LOCK_EX | LOCK_NB) != 0 && errno == EWOULDBLOCK;
                ::close(fd);
                check(held && journal.last_state() == SessionEvent::IMAGE_COMPLETE &&
                      output.bytes.size() == main_start_frame(item.mode, item.area).declared_bytes,
                      "Publication did not retain the material lock and exact image");
                published = true;
            };
            check(acquire_scan(journal, sim, output, fixture_scan_plan(item.area, item.mode), ScanReferencing(&clock), nullptr, nullptr, &result, nullptr, observer) == 0 &&
                  published && journal.last_state() == SessionEvent::SCAN_RESTED, "Cached acquisition failed");
            check(output.bytes.size() == main_start_frame(item.mode, item.area).declared_bytes &&
                  output.bytes.front() == Gl845Sim::image_byte(0) &&
                  output.bytes.back() == Gl845Sim::image_byte(output.bytes.size()-1),
                  "Cached raw frame differs");
        }
        check(sim.moves == first_moves + 4 && sim.ahb_reads == first_reads + 1 &&
              sim.hazards.empty() && sim.home() && !sim.active(),
              "Cached path did not perform two reference moves, one feed and one main read");
        const auto& direct = sim.regs_at_move.at(first_moves + 2);
        // Exact capture-derived direct feed split (RGB1200: derived).
        check(direct[0x02] == 0x18 && direct[0x6a] == 0xff &&
              direct[0x3d] == 0 && ((unsigned(direct[0x3e]) << 8) | direct[0x3f]) == item.feedl &&
              direct[0x1f] == 1 && sim.regs_at_move.at(first_moves + 3)[0x1f] == 1,
              "Direct feed differs from Windows reference");
        check(sim.afe == final_afe, "Cached AFE words differ from the calibrated ones");
        std::vector<std::string> afe_writes;
        for (std::size_t i = first_log; i < sim.log.size(); ++i)
            if (sim.log[i].compare(0, 4, "AFE ") == 0) afe_writes.push_back(sim.log[i]);
        check(afe_writes.size() == 14, "Warm AFE count differs from Windows");
        unsigned word = 8;
        for (const auto address : {5u, 6u, 7u, 2u, 3u, 4u}) {
            char expected[32];
            std::snprintf(expected, sizeof expected, "AFE %u=%03x", address,
                          static_cast<unsigned>(final_afe[address]));
            check(afe_writes[word++] == expected, "Warm AFE restore order differs from Windows");
        }
        unsigned shading = 0;
        for (std::size_t i = first_uploads; i < sim.uploads.size(); ++i) {
            const auto& upload = sim.uploads[i];
            if (upload.address != 0x10014000) continue;
            ++shading;
            check(upload.logical_bytes == result.shading.logical_bytes &&
                  upload.bytes == result.shading.bulk_bytes, "Restored shading bytes differ");
        }
        check(shading == 1, "Expected exactly one final shading upload on reuse");
        // Calibration layout must remain six-bank throughout the restore.
        // The main gray layout is written only after the final table.
        std::size_t six_banks = 0, final_afe_start = 0, table = 0, two_banks = 0;
        unsigned afe_count = 0;
        for (std::size_t i = first_log; i < sim.log.size(); ++i) {
            const auto& entry = sim.log[i];
            if (entry == "W f8=05") six_banks = i;
            if (entry.compare(0, 4, "AFE ") == 0 && ++afe_count == 9) final_afe_start = i;
            if (entry.compare(0, 12, "UP 10014000 ") == 0) table = i;
            if (entry == "W f8=23") two_banks = i;
        }
        check(six_banks != 0 && six_banks < final_afe_start && final_afe_start < table &&
              (item.mode == MainStartMode::GRAY ? two_banks > table : two_banks == 0) &&
              direct[0xf8] == (item.mode == MainStartMode::GRAY ? 0x23 : 0x05),
              "Cached SDRAM layout order differs from calibration");
        if (item.area == ScanProfile::FULL_PLATEN_300 && item.mode == MainStartMode::RGB) {
            // Five successful LockPosition uploads, then a failed cached
            // shading upload. No direct feed, retry or completed result.
            const auto before_moves = sim.moves;
            sim.unacked_write_budget = 5;
            sim.fail_upload_after = 5;
            ScanJournal journal(path.c_str(), state, false, true);
            MemoryOutput output;
            CalibrationResult failed = result;
            check(acquire_scan(journal, sim, output, fixture_scan_plan(item.area, item.mode), ScanReferencing(&clock), nullptr, nullptr, &result, &failed) == 1 &&
                  journal.last_state() == SessionEvent::UNCERTAIN && sim.moves == before_moves + 2 &&
                  output.bytes.empty() && failed.shading.bulk_bytes.empty(),
                  "Failed cached upload must never position, retry or retain a result");
        }
    }
}

// Synthetic AFE limit cases through the acquisition runtime used by SANE.
// These verify cache eligibility, not physical image quality.
void test_afe_limit_cache(const std::string& root)
{
    for (unsigned variant = 0; variant < 3; ++variant) {
        const auto path = make_directory(root, "cache-afe-limit-" + std::to_string(variant));
        ScanJournal::SessionState state;
        Gl845Sim sim;
        sim.set_cold_state();
        sim.position = kParkedBehindEdge;
        sim.unacked_write_budget = kE1UnackedTransfers;
        sim.agohome_park_depth = -kParkedBehindEdge;
        sim.calibration_white[0] = 9000; // Red target beyond PGA ceiling.
        if (variant == 1) sim.calibration_white[1] = 65535; // Green saturation.
        if (variant == 2) sim.calibration_black_base[1] = 26000; // Green offset below -255.
        SimClock clock(sim);
        const auto plan = fixture_scan_plan(ScanProfile::FULL_PLATEN_300, MainStartMode::RGB);
        CalibrationResult result;
        {
            ScanJournal journal(path.c_str(), state, false, true);
            MemoryOutput output;
            check(acquire_scan(journal, sim, output, plan, ScanReferencing(&clock),
                               nullptr, nullptr, nullptr, &result) == 0 &&
                  journal.last_state() == SessionEvent::SCAN_RESTED && sim.hazards.empty(),
                  "AFE limit fixture did not complete and rest");
        }
        const auto logfile = path + "/scanner.log";
        check(scanner_log::contains(logfile, "gain target beyond PGA maximum: R") &&
              scanner_log::contains(logfile, variant == 0 ? " INFO scan: Calibration: performed" :
                                                             " WARN scan: Calibration: performed"),
              "Wrong calibration limit or log severity");
        check(scanner_log::contains(logfile, variant == 1 ? "white saturated at minimum gain: G" :
                                                            "white saturated at minimum gain: -") &&
              scanner_log::contains(logfile, variant == 2 ? "offset out of range: G" :
                                                            "offset out of range: -"),
              "Wrong saturation or offset diagnostic");
        check(result.shading.bulk_bytes.empty() == (variant != 0),
              "Wrong calibration cache eligibility for AFE limit");
        if (variant != 0) continue;
        check(result.afe[0] == 63, "Cached gain is not the selected PGA ceiling");
        const auto reads = sim.ahb_reads;
        const auto moves = sim.moves;
        const auto uploads = sim.uploads.size();
        const auto final_afe = sim.afe;
        sim.unacked_write_budget = 5;
        {
            ScanJournal journal(path.c_str(), state, false, true);
            MemoryOutput output;
            check(acquire_scan(journal, sim, output, plan, ScanReferencing(&clock),
                               nullptr, nullptr, &result) == 0 &&
                  journal.last_state() == SessionEvent::SCAN_RESTED && sim.hazards.empty(),
                  "Gain-limited cached acquisition failed");
        }
        check(sim.moves == moves + 4 && sim.ahb_reads == reads + 1 && sim.afe == final_afe,
              "Gain-limited cache did not follow the standard direct path");
        unsigned shading = 0;
        for (std::size_t i = uploads; i < sim.uploads.size(); ++i) {
            if (sim.uploads[i].address != 0x10014000) continue;
            ++shading;
            check(sim.uploads[i].bytes == result.shading.bulk_bytes,
                  "Gain-limited cache restored different shading");
        }
        check(shading == 1 && scanner_log::contains(logfile, "Calibration: reused"),
              "Gain-limited cache did not restore one final shading table");
    }
}

// Calibration lamp lead (software policy, 2,100 ms): credit bounds and the
// conditions under which acquire_scan() grants it. Synthetic cases.
void test_lamp_credit_rules()
{
    Gl845Sim sim;
    MemoryJournal journal;
    SimClock clock(sim);
    {
        BoundedScanUsbPort port(sim, journal, captured_rgb_plan());
        check(port.lamp_lead().credit_ms == 0 && port.lamp_lead().pause_ms == -1,
              "Lamp lead set without credit");
        check(port.credit_lamp_warmup(9000, 0, clock) && port.lamp_lead().credit_ms == 2100,
              "Credit not capped at the lamp lead");
    }
    {
        BoundedScanUsbPort port(sim, journal, captured_rgb_plan());
        std::uint8_t value = 0;
        check(port.read_register(0x41, value), "Synthetic read failed");
        check(!port.credit_lamp_warmup(2100, 0, clock) && port.lamp_lead().credit_ms == 0,
              "Credit accepted after the session began");
    }
    LockPositionReport lock;
    lock.lamp_lit_ms = 2600;
    for (const auto outcome : {LockPositionOutcome::UNCERTAIN, LockPositionOutcome::HOMED}) {
        BoundedScanUsbPort port(sim, journal, captured_rgb_plan());
        lock.outcome = outcome;
        lock.lamp_lit_ms = outcome == LockPositionOutcome::HOMED ? -1 : 2600;
        credit_lock_lamp_time(port, lock, clock);
        check(port.lamp_lead().credit_ms == 0, "Credit from a failed or incomplete LockPosition");
    }
}


void test_windows_home_reference()
{
    struct Case { long position; bool broken; bool hidden; bool stall; bool refuse;
                  HomeRecoveryOutcome expected; };
    const Case cases[] = {
        {2200, false, false, false, false, HomeRecoveryOutcome::HOMED},
        {7830, false, false, false, false, HomeRecoveryOutcome::HOMED},
        {16000, false, false, false, false, HomeRecoveryOutcome::HOMED},
        {30000, false, false, false, false, HomeRecoveryOutcome::HOMED},
        // The model only stops on the sensor edge during the plateau.
        {500, false, false, false, false, HomeRecoveryOutcome::UNCERTAIN},
        {31000, false, false, false, false, HomeRecoveryOutcome::UNCERTAIN},
        {31316, false, false, false, false, HomeRecoveryOutcome::UNCERTAIN},
        {2200, true, false, false, false, HomeRecoveryOutcome::UNCERTAIN},
        {2200, false, true, false, false, HomeRecoveryOutcome::UNCERTAIN},
        {2200, false, false, true, false, HomeRecoveryOutcome::UNCERTAIN},
        {2200, false, false, false, true, HomeRecoveryOutcome::UNCERTAIN},
    };
    unsigned stall_read = 0;
    for (const auto& item : cases) {
        Gl845Sim sim;
        sim.set_cold_state();
        sim.position = item.position;
        sim.unacked_write_budget = kE1UnackedTransfers;
        TransactionsE1Link link(sim);
        std::ostringstream log;
        e1core::apply_e1_off_home_from_cold(link, log);
        sim.home_stop_broken = item.broken;
        if (item.hidden) sim.hide_home_after_moves = 0;
        if (item.stall) sim.stall_register_read = static_cast<int>(stall_read);
        MemoryJournal journal;
        if (item.refuse) journal.refuse = "RECOVERY_REV_SENT";
        SimClock clock(sim);
        HomeRecovery recovery(sim, journal, clock, log);
        const auto report = recovery.run();
        if (report.outcome != item.expected)
            std::cerr << "Windows reference position " << item.position << ": " << report.reason << '\n';
        check(report.outcome == item.expected && sim.hazards.empty(),
              "Windows reference recovery outcome differs");
        check(sim.moves == (item.refuse ? 0u : 1u), "Unexpected MOVE count");
        if (item.refuse) {
            check(journal.has("RECOVERY_POWER") && !journal.has("RECOVERY_REV_SENT"),
                  "Move was not refused by journal failure");
            continue;
        }
        const auto& regs = sim.regs_at_move.at(0);
        check(regs[0x02] == 0x1c && regs[0x6a] == 0xff && regs[0x3d] == 0 &&
              regs[0x3e] == 0x71 && regs[0x3f] == 0xe8,
              "Windows EnsureHome count differs from captured reference");
        check(sim.uploads.size() >= 2 &&
              sim.uploads[sim.uploads.size() - 2].address == 0x1000c000u &&
              sim.uploads.back().address == 0x10010000u &&
              sim.uploads.back().bytes == motor_curve_bytes(motor_curve(MotorCurveKind::HOME)) &&
              sim.uploads[sim.uploads.size() - 2].bytes == sim.uploads.back().bytes,
              "Windows HOME curve differs");
        if (item.expected == HomeRecoveryOutcome::HOMED) {
            check(journal.has("RECOVERY_REV_HOME") && sim.position <= 0 &&
                  sim.position == -280 && sim.regs[0x02] == 0x48,
                  "Windows reference success must restore verified idle E1");
            if (!stall_read) stall_read = sim.reads_at_move + 6;
        } else {
            check(!journal.has("RECOVERY_REV_HOME"), "Fault accepted as a HOME stop");
            const auto move = std::find(sim.log.begin(), sim.log.end(), "W 0f=01");
            check(move != sim.log.end() &&
                  std::find_if(move + 1, sim.log.end(), [](const std::string& entry) {
                      return entry.compare(0, 2, "W ") == 0; }) == sim.log.end(),
                  "Unexpected cleanup or retry after failed reference move");
            if (!item.stall)
                check(sim.position == item.position - 31200, "Synthetic count end differs");
        }
    }
    Gl845Sim sim;
    sim.set_cold_state();
    sim.position = 2200;
    sim.unacked_write_budget = kE1UnackedTransfers;
    TransactionsE1Link link(sim);
    std::ostringstream log;
    e1core::apply_e1_off_home_from_cold(link, log);
    sim.position = 0;
    MemoryJournal journal;
    SimClock clock(sim);
    const auto before = sim.control_outs;
    HomeRecovery recovery(sim, journal, clock, log);
    check(recovery.run().outcome == HomeRecoveryOutcome::REFUSED_PREPOWER &&
          sim.control_outs == before && journal.events.empty(),
          "Already asserted HOME must refuse before writes");
    // Alternate early-edge hypothesis, not a measured controller property.
    for (long position : {500L, 1019L, 1020L}) {
        Gl845Sim device;
        device.set_cold_state();
        device.position = position;
        device.unacked_write_budget = kE1UnackedTransfers;
        device.home_stop_during_acceleration = true;
        TransactionsE1Link transport(device);
        std::ostringstream quiet;
        e1core::apply_e1_off_home_from_cold(transport, quiet);
        MemoryJournal events;
        SimClock time(device);
        HomeRecovery candidate(device, events, time, quiet);
        const auto result = candidate.run();
        check(result.outcome == HomeRecoveryOutcome::HOMED && device.moves == 1 &&
              device.hazards.empty(), "Early-edge hypothesis did not verify HOME stop");
    }
    std::cout << "OPTICBOOK4800_WINDOWS_HOME_REFERENCE_OFFLINE_OK\n";
}

void test_recovery_inspection(const std::string& root)
{
    using I = HomeRecoveryInspection;
    
    struct Case { long position; bool cold; bool power; bool scan; I expected; };
    const Case cases[] = {
        {500, true, false, false, I::OFF_HOME_COLD},
        {-30, true, false, false, I::HOME_IDLE},
        {500, false, false, false, I::UNKNOWN},
        {500, true, true, false, I::ACTIVE},
        {-30, true, true, false, I::ACTIVE},
        {-30, true, false, true, I::ACTIVE},
        {500, true, false, true, I::ACTIVE},
    };
    unsigned index = 0;
    for (const auto& item : cases) {
        Gl845Sim device;
        if (item.cold) device.set_cold_state();
        device.position = item.position;
        if (item.power) device.regs[0x02] |= 0x10;
        if (item.scan) device.regs[0x01] |= 1;
        TransactionsE1Link link(device);
        std::ostringstream quiet;
        check(inspect_home_recovery(e1core::snapshot(link, quiet, "inspection")) == item.expected &&
              device.control_outs == 0, "Recovery inspection result differs");
        if (item.expected == I::OFF_HOME_COLD) continue;
        const auto path = make_directory(root, "state-inspect-recovery-" + std::to_string(index++));
        ScanJournal::SessionState session;
        ScanJournal journal(path.c_str(), session, false, true);
        SimClock time(device);
        int status = 1;
        try { status = recover_home(journal, device, time); }
        catch (const std::exception&) {}
        check(status != 0 && device.control_outs == 0 && device.moves == 0 &&
              journal.last_state() == SessionEvent::NONE,
              "Recovery refusal changed hardware or reconciled the incident");
    }
    std::cout << "OPTICBOOK4800_RECOVERY_INSPECTION_OFFLINE_OK\n";
}


// Start counting at the first core-index-zero read after cancellation's
// SCAN clear. Fail a single synthetic transfer, or clear PWRBIT on one
// of the two distinct power observations. No production I/O is involved.
struct CancelCleanupFault final : ScanUsbTransactions {
    Gl845Sim& sim;
    unsigned fault_at;
    bool lose_power;
    bool started = false;
    bool power_injected = false;
    unsigned calls = 0;

    CancelCleanupFault(Gl845Sim& model, unsigned ordinal, bool power)
        : sim(model), fault_at(ordinal), lose_power(power) {}

    bool fault()
    {
        return started && ++calls == fault_at;
    }

    int control_in(std::uint8_t type, std::uint8_t request, std::uint16_t value,
                   std::uint16_t index, std::uint8_t* data, unsigned length,
                   unsigned timeout) override
    {
        if (sim.cancelled_images && request == 0x0c && index == 0)
            started = true;
        const bool inject = fault();
        if (inject && !lose_power) return -7;
        const int result = sim.control_in(type, request, value, index, data, length, timeout);
        if (inject) {
            check(request == 0x04 && index == 0x4122 && result == 2,
                  "Expected a REG41 power observation");
            data[0] &= 0x7f;
            power_injected = true;
        }
        return result;
    }
    int control_out(std::uint8_t type, std::uint8_t request, std::uint16_t value,
                    std::uint16_t index, const std::uint8_t* data, unsigned length,
                    unsigned timeout) override
    {
        if (fault()) return -7;
        return sim.control_out(type, request, value, index, data, length, timeout);
    }
    int bulk_in(std::uint8_t endpoint, std::uint8_t* data, std::size_t length,
                unsigned timeout) override
    {
        if (fault()) return -7;
        return sim.bulk_in(endpoint, data, length, timeout);
    }
    int bulk_out(std::uint8_t endpoint, const std::uint8_t* data, std::size_t length,
                 unsigned timeout) override
    {
        if (fault()) return -7;
        return sim.bulk_out(endpoint, data, length, timeout);
    }
    void pause_ms(unsigned duration) override
    {
        if (started) ++calls;
        sim.pause_ms(duration);
    }
};

void test_cancel_cleanup_faults(const std::string& root)
{
    // Observed (USB; HARDWARE.md): core read, gamma header/ack/bulk,
    // REG06 read, REG02 write/ack, two REG41 reads, lamp on/off write/ack.
    constexpr unsigned kCleanupTransfers = 13;
    for (unsigned variant = 1; variant <= kCleanupTransfers + 2; ++variant) {
        const bool lose_power = variant > kCleanupTransfers;
        const unsigned ordinal = lose_power ? variant - kCleanupTransfers + 7 : variant;
        const auto state = make_directory(root, "state-cancel-cleanup-" + std::to_string(variant));
        ScanJournal::SessionState session;
        Gl845Sim sim;
        sim.set_cold_state();
        sim.position = kParkedBehindEdge;
        sim.agohome_park_depth = -kParkedBehindEdge;
        sim.unacked_write_budget = kE1UnackedTransfers;
        std::atomic<bool> token{false};
        sim.request_cancel = &token;
        SimClock clock(sim);
        CancelCleanupFault usb(sim, ordinal, lose_power);
        ScanJournal journal(state.c_str(), session, false, true);
        MemoryOutput output;
        const auto status = acquire_scan(journal, usb, output,
            fixture_scan_plan(ScanProfile::FULL_PLATEN_300, MainStartMode::RGB),
            ScanReferencing(&clock), &token);
        check(status == 1 && token.load() && output.bytes.size() == 65536 &&
              usb.started && usb.calls == ordinal && usb.power_injected == lose_power &&
              sim.moves == 12 && sim.hazards.empty() &&
              (sim.regs[0x01] & 1) == 0 && journal.last_state() == SessionEvent::UNCERTAIN &&
              !journal.clear_to_start(),
              "Cancel cleanup fault did not stop at the first failed transfer/check");
    }
    std::cout << "OPTICBOOK4800_CANCEL_CLEANUP_FAULTS_OFFLINE_OK\n";
}

void test_early_cancel(const std::string& root)
{
    for (bool during_lock : {false, true}) {
        const auto state = make_directory(root, during_lock ? "state-cancel-lock" : "state-cancel-init");
        ScanJournal::SessionState session;
        Gl845Sim sim;
        sim.set_cold_state();
        sim.position = kParkedBehindEdge;
        sim.unacked_write_budget = kE1UnackedTransfers;
        std::atomic<bool> token{false};
        sim.request_cancel = &token;
        sim.cancel_during_init = !during_lock;
        sim.cancel_during_lock = during_lock;
        SimClock clock(sim);
        ScanJournal journal(state.c_str(), session, false, true);
        MemoryOutput output;
        check(acquire_scan(journal, sim, output, fixture_scan_plan(ScanProfile::FULL_PLATEN_300, MainStartMode::RGB),
                           ScanReferencing(&clock),
                           &token) == 2 && token.load() && output.bytes.empty() &&
              sim.moves == (during_lock ? 2u : 0u) && sim.home() && !sim.active() &&
              journal.last_state() == (during_lock ? SessionEvent::LOCK_RESTED : SessionEvent::ABORTED_PREPOWER) &&
              journal.clear_to_start(), "Cancellation in initialization/LockPosition differed");
    }
    const struct Case { const char* name; ScanProfile area; MainStartMode mode; unsigned fault; }
    cases[] = {
        {"rgb300", ScanProfile::FULL_PLATEN_300, MainStartMode::RGB, 0},
        {"gray300", ScanProfile::FULL_PLATEN_300, MainStartMode::GRAY, 0},
        {"rgb100", ScanProfile::FULL_PLATEN_100, MainStartMode::RGB, 0},
        {"rgb600", ScanProfile::FULL_PLATEN_600, MainStartMode::RGB, 0},
        {"tail-failure", ScanProfile::FULL_PLATEN_300, MainStartMode::RGB, 1},
        {"short-tail", ScanProfile::FULL_PLATEN_300, MainStartMode::RGB, 8},
        {"core-failure", ScanProfile::FULL_PLATEN_300, MainStartMode::RGB, 2},
        {"alternate-completed-core-status", ScanProfile::FULL_PLATEN_300, MainStartMode::RGB, 0},
        {"core-status-read-error", ScanProfile::FULL_PLATEN_300, MainStartMode::RGB, 3},
        {"core-status-short-read", ScanProfile::FULL_PLATEN_300, MainStartMode::RGB, 6},
        {"no-home", ScanProfile::FULL_PLATEN_300, MainStartMode::RGB, 4},
        {"calibration-request", ScanProfile::FULL_PLATEN_300, MainStartMode::RGB, 0},
        {"mid-image", ScanProfile::FULL_PLATEN_300, MainStartMode::RGB, 0},
        {"gray100", ScanProfile::FULL_PLATEN_100, MainStartMode::GRAY, 0},
        {"gray600", ScanProfile::FULL_PLATEN_600, MainStartMode::GRAY, 0},
        {"core-busy", ScanProfile::FULL_PLATEN_300, MainStartMode::RGB, 0},
        {"core-busy-timeout", ScanProfile::FULL_PLATEN_300, MainStartMode::RGB, 5},
        {"core-bit2-busy-timeout", ScanProfile::FULL_PLATEN_300, MainStartMode::RGB, 7},
    };
    for (const auto& c : cases) {
        const auto state = make_directory(root, std::string("state-cancel-") + c.name);
        ScanJournal::SessionState session;
        Gl845Sim sim;
        sim.set_cold_state();
        sim.position = kParkedBehindEdge;
        sim.agohome_park_depth = -kParkedBehindEdge;
        sim.unacked_write_budget = kE1UnackedTransfers;
        std::atomic<bool> token{true};
        SimClock clock(sim);
        const auto referencing = ScanReferencing(&clock);
        {
            ScanJournal journal(state.c_str(), session, false, true);
            MemoryOutput output;
            check(acquire_scan(journal, sim, output, fixture_scan_plan(c.area, c.mode), referencing, &token) == 2 &&
                  sim.control_outs == 0 && journal.last_state() == SessionEvent::NONE, "Pre-start cancellation wrote");
        }
        token.store(false);
        sim.request_cancel = &token;
        const bool mid = std::string(c.name) == "mid-image";
        const std::uint32_t expected_prefix = mid ? 65536 * 65u : 65536;
        sim.cancel_during_calibration = std::string(c.name) == "calibration-request";
        // Isolate the calibration request: the main-image trigger must not
        // independently raise the token and mask an unexercised scenario.
        sim.cancel_after_bytes = sim.cancel_during_calibration ? 26950950 : expected_prefix;
        sim.cancel_tail_read_result = c.fault == 1 ? -7 : c.fault == 8 ? 511 : 512;
        sim.fail_cancel_core = c.fault == 2;
        // Synthetic 0x02 is not observed in the seven cancel captures, but
        // meets the Windows binary's (status & 0x0c) == 0 predicate.
        if (std::string(c.name) == "alternate-completed-core-status")
            sim.cancel_completed_status = 0x02;
        sim.cancel_status_read_result = c.fault == 3 ? -7 : c.fault == 6 ? 0 : 1;
        sim.no_return_home = c.fault == 4;
        sim.cancel_busy_status = c.fault == 7 ? 0x16 : 0x1a;
        sim.cancel_busy_polls = c.fault == 5 || c.fault == 7 ? 20 :
                                std::string(c.name) == "core-busy" ? 3 : 0;
        {
            ScanJournal journal(state.c_str(), session, false, true);
            MemoryOutput output;
            check(journal.record(SessionEvent::RECOVERY_POWER) && journal.record(SessionEvent::RECOVERY_HOMED), "Cannot seed recovery provenance");
            auto status = acquire_scan(journal, sim, output, fixture_scan_plan(c.area, c.mode), referencing, &token);
            check(output.bytes.size() == expected_prefix && token.load(),
                  "Image was not interrupted");
            check(sim.moves == 12 && sim.hazards.empty(), "Cancel introduced a new movement");
            if (c.fault) {
                check(status == 1 && journal.last_state() == SessionEvent::UNCERTAIN &&
                      !journal.clear_to_start(), "Failed cancel allowed reuse");
                check(scanner_log::session_events(state + "/scanner.log").find("POSITION_UNVERIFIED\nUNCERTAIN\n") !=
                      std::string::npos, "Fault did not invalidate recovery position");
                if (c.fault != 4) {
                    check((sim.regs[0x01] & 1) != 0 &&
                          journal.last_state() == SessionEvent::UNCERTAIN,
                          "Transfer failure must not proceed to SCAN clear");
                }
                if (c.fault == 5 || c.fault == 7)
                    check(sim.cancel_status_reads == 16 && sim.cancel_busy_polls == 4,
                          "Busy core exceeded the bounded poll budget");
                if (c.fault == 3 || c.fault == 6)
                    check(sim.cancel_status_reads == 1,
                          "Failed core status read was retried");
            } else {
                check(status == 2 && journal.last_state() == SessionEvent::CANCEL_RESTED &&
                      journal.clear_to_start() && !journal.recovery_since_scan() && sim.home() && !sim.active() &&
                      sim.cancelled_images == 1 && sim.regs[0x02] == 0x48,
                      "Cancellation did not restore HOME and idle");
                // The explicit waits approximate the two measured Windows
                // intervals; synthetic time excludes transport latency.
                check(sim.cancel_tail_to_8d_ms == 15 &&
                      sim.cancel_clear_ack_to_core_ms == 3,
                      "Cancel suffix pacing differed");
                check(sim.cancel_status_reads ==
                          (std::string(c.name) == "core-busy" ? 4u : 1u),
                      "Unexpected core status poll count");
                check(contains_in_order(sim.log, {"CANCEL AHB", "W 03=10", "W 03=00",
                      "W 01=22", "AUTO return", "CANCEL gamma read", "W 02=30",
                      "W 03=10", "W 03=00", "W 02=48"}), "Cancel suffix differed");
            }
        }
        if (!c.fault) {
            sim.request_cancel = nullptr;
            token.store(false);
            sim.unacked_write_budget = 5;
            ScanJournal journal(state.c_str(), session, false, true);
            MemoryOutput output;
            check(acquire_scan(journal, sim, output, fixture_scan_plan(ScanProfile::FULL_PLATEN_300, MainStartMode::RGB),
                               referencing, &token) == 0 &&
                  journal.last_state() == SessionEvent::SCAN_RESTED &&
                  output.bytes.size() == 26950950 && sim.hazards.empty(),
                  "Warm scan after cancellation failed");
        }
    }
    // A cancellation arriving on the final image block cannot use the
    // 512-byte suffix; the normal HOME path must still complete.
    {
        const auto state = make_directory(root, "state-cancel-eof");
        ScanJournal::SessionState session;
        Gl845Sim sim;
        sim.position = kParkedBehindEdge;
        sim.agohome_park_depth = -kParkedBehindEdge;
        std::atomic<bool> token{false};
        sim.request_cancel = &token;
        sim.cancel_after_bytes = 26950950;
        SimClock clock(sim);
        ScanJournal journal(state.c_str(), session, false, true);
        MemoryOutput output;
        check(acquire_scan(journal, sim, output, fixture_scan_plan(ScanProfile::FULL_PLATEN_300, MainStartMode::RGB),
                           ScanReferencing(&clock),
                           &token) == 0 && token.load() && sim.cancelled_images == 0 &&
              journal.last_state() == SessionEvent::SCAN_RESTED && sim.hazards.empty(),
              "Late cancellation did not follow normal HOME");
    }
    // A USB fault during a calibration transfer remains UNCERTAIN even
    // if the user also asked to cancel. Never infer a position from SENT.
    {
        const auto state = make_directory(root, "state-cancel-calibration-usb-fault");
        ScanJournal::SessionState session;
        Gl845Sim sim;
        sim.position = kParkedBehindEdge;
        std::atomic<bool> token{false};
        sim.request_cancel = &token;
        sim.cancel_during_calibration = true;
        // The first calibration read raises the request; the second fails.
        sim.fail_bulk_of_read = 2;
        SimClock clock(sim);
        ScanJournal journal(state.c_str(), session, false, true);
        MemoryOutput output;
        CalibrationResult incomplete;
        check(acquire_scan(journal, sim, output, fixture_scan_plan(ScanProfile::FULL_PLATEN_300, MainStartMode::RGB),
                           ScanReferencing(&clock),
                           &token, nullptr, nullptr, &incomplete) == 1 &&
              incomplete.shading.bulk_bytes.empty() && token.load() && output.bytes.empty() &&
              sim.cancelled_images == 0 &&
              !journal.clear_to_start() &&
              scanner_log::session_events(state + "/scanner.log").find("POSITION_UNVERIFIED\nUNCERTAIN\n") != std::string::npos,
              "Calibration communication loss left an eligible position");
    }
}


/** Retain same-process origin, or reference afresh after losing process provenance. */
void test_fresh_idle_e1(const std::string& root)
{
    for (bool fresh : {false, true}) {
        const auto state = make_directory(root, fresh ? "state-fresh-idle-e1" : "state-kept-origin");
        Gl845Sim sim;
        sim.set_cold_state();
        sim.position = kParkedBehindEdge;
        sim.agohome_park_depth = -kParkedBehindEdge;
        sim.unacked_write_budget = kE1UnackedTransfers;
        SimClock clock(sim);
        std::atomic<bool> cancel{false};
        sim.request_cancel = &cancel;
        sim.cancel_during_lock = true;
        ScanJournal::SessionState first, new_process;
        {
            ScanJournal journal(state.c_str(), first, false, true);
            MemoryOutput discarded;
            check(acquire_scan(journal, sim, discarded, fixture_scan_plan(ScanProfile::FULL_PLATEN_300, MainStartMode::RGB),
                               ScanReferencing(&clock), &cancel) == 2 &&
                  journal.last_state() == SessionEvent::LOCK_RESTED && sim.home() && !sim.active(),
                  "LockPosition cancellation did not leave idle E1");
        }
        sim.request_cancel = nullptr;
        sim.cancel_during_lock = false;
        const auto before = sim.moves;
        check(::unlink((state + "/scanner.log").c_str()) == 0, "remove diagnostic history");
        ScanJournal journal(state.c_str(), fresh ? new_process : first, false, true);
        MemoryOutput output;
        check(acquire_scan(journal, sim, output, fixture_scan_plan(ScanProfile::FULL_PLATEN_300),
                           ScanReferencing(&clock)) == 0 &&
              journal.last_state() == SessionEvent::SCAN_RESTED && sim.hazards.empty() &&
              sim.moves - before == (fresh ? 12u : 10u) &&
              scanner_log::session_events(state + "/scanner.log").find("E1_KEPT\n") != std::string::npos,
              "Idle E1 after LockPosition cancellation was not admitted");
    }
}
} // namespace

int main(int argc, char** argv)
{
    try {
        check(argc == 2, "Usage: harness EMPTY_DIRECTORY");
        test_lock_sequence();
        test_lock_faults();
        test_restoration_failure_is_uncertain();
        test_second_lock_from_sensor_stop_is_bounded();
        test_park_depth_sweep();
        test_single_use_and_gate_constants();
        test_lock_timing_and_lamp_time();
        test_lamp_credit_rules();
        test_windows_home_reference();
        test_recovery_inspection(argv[1]);
        test_fresh_idle_e1(argv[1]);
        test_early_cancel(argv[1]);
        test_cancel_cleanup_faults(argv[1]);
        test_cached_calibration(argv[1]);
        test_afe_limit_cache(argv[1]);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "FAILED: %s\n", error.what());
        return 1;
    }
    std::puts("OPTICBOOK4800_LOCK_POSITION_OFFLINE_OK");
    return 0;
}

