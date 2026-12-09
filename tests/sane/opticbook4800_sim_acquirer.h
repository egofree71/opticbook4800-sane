// SPDX-License-Identifier: GPL-2.0-or-later

#ifndef TESTS_SANE_OPTICBOOK4800_SIM_ACQUIRER_H
#define TESTS_SANE_OPTICBOOK4800_SIM_ACQUIRER_H

/**
 * @file
 * @brief Test-only acquirer: the material-first policy over the synthetic GL845.
 *
 * Included only by sane/standalone/opticbook4800_sane_backend.cpp when it is
 * built with OPTICBOOK4800_SANE_BACKEND_SIMULATION (failing libusb stubs).
 * It cannot reach a scanner. The real HardwareAcquirer and this class derive
 * from the same MaterialAcquirer, so admission, recovery, cancellation and
 * calibration reuse are identical; only the transport, clock and lock
 * directory differ.
 */

#if !defined(OPTICBOOK4800_SANE_BACKEND_SIMULATION)
#error "The simulation acquirer is test-only"
#endif

#include "../../sane/standalone/opticbook4800_material_acquirer.h"
#include "gl845_scan_sim.h"
#include "usb_transcript.h"

#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

namespace opticbook4800 {
namespace simulation {

/**
 * Simulation: one synthetic GL845 for the whole process (not power-cycled
 * unless $OPTICBOOK4800_SIM_POWER_FILE says so, see sim_powered(), so that
 * successive scans, close/reopen and preview-then-scan reuse the rested
 * session), journal in $OPTICBOOK4800_SIM_STATE_DIR.
 * $OPTICBOOK4800_SIM_FAULT selects one fault on the Nth acquisition (1-based):
 * lock-fail:N (the HOME stop fails), preflight-stall:N (first register read),
 * main-disconnect:N, main-short:N, return-fail:N, or, K counted within that acquisition,
 * cal-stall:N:K (the Kth scan start never gets data), cal-bulk-fail:N:K (the
 * Kth AHB read's bulk IN times out), afe-flat-black:N:K (from the Kth AHB read
 * on, optical black ignores the AFE offset), read-stall:N:K / read-flip:N:K
 * (the Kth single-register read of that acquisition STALLs / returns its
 * value XOR 0xFF; K up to 5 digits), throw-logic:N:K / throw-int:N:K (that
 * read throws a std::logic_error / a plain int: a software fault, not a USB
 * error). The five preliminary calibration
 * lines are starts and reads 1..5. $OPTICBOOK4800_SIM_TRAFFIC_LOG, if set,
 * receives one line per acquisition: "<n> <log entries> <log hash> <USB calls>
 * <USB transcript hash>". $OPTICBOOK4800_SIM_FAILURE_LOG, if set, receives
 * "<n> <USB calls> <USB transcript hash> <register reads>" for an acquisition
 * that ended without that line (a refused or failed acquisition). The log hash covers host writes, uploads and
 * actions; the transcript hash covers every USB call, its parameters, data,
 * result and every pause (tests/sane/usb_transcript.h). Tests use them to show
 * that the area never changes the traffic and that it equals the trial tool's.
 */
struct SimWorld {
    gl845sim::Gl845Sim sim;
    opticbook4800_test::UsbTranscript<ScanUsbTransactions> transcript{sim};
    unsigned acquisitions = 0;
    unsigned connection = 1;
    std::size_t log_mark = 0;
    bool in_acquisition = false;   ///< Set by before_acquisition(), cleared by release().
    bool traffic_logged = false;   ///< after_acquisition() ran for the current acquisition.
    SimWorld()
    {
        sim.set_cold_state();
        sim.unacked_write_budget = 7; // Cold E1 may now run outside an acquisition.
        sim.absolute_image = true;
        sim.position = -262;
        // Fixed synthetic fixture; never reads a physical scanner.
        if (std::getenv("OPTICBOOK4800_SIM_COLD_OFF_HOME")) sim.position = 2200;
        if (std::getenv("OPTICBOOK4800_SIM_COLD_SHALLOW_HOME")) sim.position = -40;
        sim.agohome_park_depth = 262;
    }
};

// Own the fixture before the backend's shutdown guard, but initialize it
// lazily on the first actual simulation operation (tests set cold-position
// options after sane_open). The static reference retains thread-safe C++11
// initialization without a second nontrivial destructor.
inline std::unique_ptr<SimWorld>& world_storage()
{
    static std::unique_ptr<SimWorld> instance;
    return instance;
}

inline SimWorld& world()
{
    static SimWorld& instance = []() -> SimWorld& {
        auto& storage = world_storage();
        storage.reset(new SimWorld);
        return *storage;
    }();
    return instance;
}

/**
 * Scanner power, read from $OPTICBOOK4800_SIM_POWER_FILE at every device
 * lookup, transport opening and button read (no variable: always on, one
 * power-on for the whole process). The file holds "off" (switched off: the
 * device is absent from USB) or "on <generation>". A generation other than
 * the last one seen is a power cycle at rest: every controller state is
 * lost (cold registers), the carriage stays where it rested. Observed
 * (Linux, 19 November 2026; docs/HARDWARE.md, normal use and the stationary
 * probe): a power cycle after SCAN_RESTED does not move the carriage. This
 * models the scanner, not the backend: the backend keeps no USB handle or
 * controller state between acquisitions.
 */
inline bool sim_powered()
{
    const char* path = std::getenv("OPTICBOOK4800_SIM_POWER_FILE");
    if (!path || !*path) return true;
    std::string state = "on", generation = "0";
    if (FILE* file = std::fopen(path, "r")) {
        char a[16] = {0}, b[16] = {0};
        const int fields = std::fscanf(file, "%15s %15s", a, b);
        if (fields >= 1) state = a;
        if (fields == 2) generation = b;
        std::fclose(file);
    }
    if (state == "off") return false;
    static std::string seen = "0";
    if (generation != seen) {
        seen = generation;
        ++world().connection;
        // A new power-on: every controller state is lost; the carriage, the
        // elapsed model time and the event log carry over.
        auto& sim = world().sim;
        gl845sim::Gl845Sim fresh;
        fresh.set_cold_state();
        fresh.unacked_write_budget = 7;
        fresh.absolute_image = true;
        fresh.position = sim.position;
        fresh.agohome_park_depth = sim.agohome_park_depth;
        fresh.elapsed_ms = sim.elapsed_ms;
        fresh.log = std::move(sim.log);
        sim = std::move(fresh);
    }
    return true;
}

struct SimClockSource final : LockPositionClock {
    std::uint64_t now_ms() override { return world().sim.elapsed_ms; }
};

/**
 * Scripted button endpoint. $OPTICBOOK4800_SIM_BUTTONS lists "N=VALUE"
 * entries (comma-separated): the Nth read of this process (1-based) returns
 * VALUE, one of color, gray, bw, delete (the observed or INI codes), a byte
 * 0xNN, busy or error; every other read times out. Each read is appended to
 * $OPTICBOOK4800_SIM_BUTTON_LOG ("<n> <result>"); a read during an
 * acquisition of this process is logged as "<n> HAZARD" and fails. With
 * $OPTICBOOK4800_SIM_BUTTON_READ_MS, each read first logs "<n> begin" and
 * then lasts that long (nanosleep, a cancellation point): a read cut short
 * by thread cancellation leaves a "begin" without a result.
 */
class SimButtonSource final : public saneapi::ButtonEventSource {
public:
    saneapi::ButtonRead read_event(unsigned timeout_ms) override
    {
        using Kind = saneapi::ButtonRead::Kind;
        static unsigned count = 0;
        const unsigned n = ++count;
        if (const char* delay = std::getenv("OPTICBOOK4800_SIM_BUTTON_READ_MS")) {
            append_log(std::to_string(n) + " begin");
            const long ms = std::strtol(delay, nullptr, 10);
            struct timespec pause = {ms / 1000, (ms % 1000) * 1000000L};
            nanosleep(&pause, nullptr);
        }
        saneapi::ButtonRead read;
        std::string result = "none";
        if (!sim_powered()) {
            read.kind = Kind::ERROR;
            read.detail = "scanner 07b3:1301 not found";
            result = "absent";
        } else if (timeout_ms != saneapi::kButtonReadTimeoutMs) {
            read.kind = Kind::ERROR;
            result = "HAZARD-timeout";
        } else if (world().in_acquisition) {
            read.kind = Kind::ERROR;
            read.detail = "read during an acquisition";
            result = "HAZARD";
        } else {
            const std::string value = scripted(n);
            if (value == "busy") {
                read.kind = Kind::BUSY;
                read.detail = "simulated busy interface";
                result = value;
            } else if (value == "error") {
                read.kind = Kind::ERROR;
                read.detail = "simulated failure";
                result = value;
            } else if (!value.empty()) {
                read.kind = Kind::EVENT;
                read.code = code_of(value);
                result = value;
            }
        }
        append_log(std::to_string(n) + " " + result);
        if (read.kind == Kind::NONE || read.kind == Kind::EVENT)
            read.connection = world().connection;
        return read;
    }

private:
    static void append_log(const std::string& line)
    {
        if (const char* path = std::getenv("OPTICBOOK4800_SIM_BUTTON_LOG")) {
            if (FILE* file = std::fopen(path, "a")) {
                std::fprintf(file, "%s\n", line.c_str());
                std::fclose(file);
            }
        }
    }
    static std::string scripted(unsigned n)
    {
        const char* spec = std::getenv("OPTICBOOK4800_SIM_BUTTONS");
        if (!spec) return std::string();
        std::stringstream list(spec);
        std::string entry;
        while (std::getline(list, entry, ',')) {
            const auto equal = entry.find('=');
            if (equal != std::string::npos && entry.substr(0, equal) == std::to_string(n))
                return entry.substr(equal + 1);
        }
        return std::string();
    }
    static std::uint8_t code_of(const std::string& value)
    {
        const char* names[] = {"color", "gray", "bw", "delete"};
        for (std::size_t i = 0; i < saneapi::kPanelButtonCount; ++i)
            if (value == names[i]) return saneapi::kButtonCodes[i];
        return static_cast<std::uint8_t>(std::strtoul(value.c_str(), nullptr, 16));
    }
};

class SimulationAcquirer final : public MaterialAcquirer {
public:
    SimulationAcquirer()
    {
        buttons_.reset(new SimButtonSource());
    }
    saneapi::ButtonEventSource* buttons() override { return buttons_.get(); }
    void release() override
    {
        auto& w = world();
        if (w.in_acquisition && !w.traffic_logged) {
            if (const char* path = std::getenv("OPTICBOOK4800_SIM_FAILURE_LOG")) {
                if (FILE* file = std::fopen(path, "a")) {
                    std::fprintf(file, "%u %zu %016llx %u\n", w.acquisitions, w.transcript.calls(),
                                 static_cast<unsigned long long>(w.transcript.hash()),
                                 w.sim.register_reads);
                    std::fclose(file);
                }
            }
        }
        w.in_acquisition = false;
        MaterialAcquirer::release();
    }
private:
    std::unique_ptr<saneapi::ButtonEventSource> buttons_;
    bool fresh_session() const override
    {
        return std::getenv("OPTICBOOK4800_SIM_FRESH_SESSION") != nullptr;
    }
    bool private_fixture() const override { return true; }
    const char* state_directory() override
    {
        const char* path = std::getenv("OPTICBOOK4800_SIM_STATE_DIR");
        if (!path || !*path) throw std::runtime_error("OPTICBOOK4800_SIM_STATE_DIR not set");
        return path;
    }
    void open_transport() override
    {
        // Same refusal as the hardware LibusbTransactions when the scanner
        // is switched off: before any journal record or USB request.
        if (!sim_powered()) throw std::runtime_error("Scanner 07b3:1301 not found");
    }
    void close_transport() override {}
    ScanUsbTransactions& transport() override { return world().transcript; }
    LockPositionClock& clock() override { return clock_; }
    unsigned connection_id() const noexcept override { return world().connection; }
    SANE_Status enumerated_connection(unsigned& connection) override
    {
        connection = sim_powered() ? world().connection : 0;
        return SANE_STATUS_GOOD;
    }
    void before_acquisition() override
    {
        auto& w = world();
        w.in_acquisition = true;
        w.traffic_logged = false;
        ++w.acquisitions;
        w.log_mark = w.sim.log.size();
        // Model tolerance for the E1 transfers sent without a 0x20 read.
        w.sim.unacked_write_budget = w.sim.core_writes == 0 ? 7 : 5;
        w.transcript.reset();
        w.sim.first_main_bulk_delay_ms = 0;
        if (const char* delay = std::getenv("OPTICBOOK4800_SIM_FIRST_MAIN_BULK_MS")) {
            const long ms = std::strtol(delay, nullptr, 10);
            if (ms > 0 && ms <= 500) w.sim.first_main_bulk_delay_ms = static_cast<unsigned>(ms);
        }
        // Synthetic scheduling window after enough raw bytes for RGB lookahead.
        const char* gate = std::getenv("OPTICBOOK4800_SIM_PREFIX_GATE");
        w.sim.prefix_gate = gate ? gate : "";
        w.sim.prefix_blocks = 8;
        if (const char* blocks = std::getenv("OPTICBOOK4800_SIM_PREFIX_BLOCKS")) {
            const long n = std::strtol(blocks, nullptr, 10);
            if (n > 0 && n <= 64) w.sim.prefix_blocks = static_cast<unsigned>(n);
        }
        w.sim.prefix_fault = std::getenv("OPTICBOOK4800_SIM_PREFIX_FAULT") != nullptr;
        const char* fault = std::getenv("OPTICBOOK4800_SIM_FAULT");
        if (!fault) return;
        const std::string spec(fault), n = std::to_string(w.acquisitions);
        if (spec == "lock-fail:" + n) { w.sim.home_stop_broken = true; return; }
        if (spec == "preflight-stall:" + n) {
            w.sim.stall_register_read = static_cast<int>(w.sim.register_reads) + 1;
            return;
        }
        if (spec == "main-disconnect:" + n) { w.sim.first_main_bulk_fault = -4; return; }
        if (spec == "main-short:" + n) { w.sim.first_main_bulk_fault = 1; return; }
        if (spec == "return-fail:" + n) { w.sim.no_return_home = true; return; }
        const auto step = [&spec, &n](const char* kind) -> int {
            const std::string prefix = std::string(kind) + ":" + n + ":";
            if (spec.compare(0, prefix.size(), prefix) != 0) return -1;
            const std::string k = spec.substr(prefix.size());
            if (k.empty() || k.size() > 2 ||
                k.find_first_not_of("0123456789") != std::string::npos) return -1;
            return std::atoi(k.c_str());
        };
        const auto read_index = [&spec, &n](const char* kind) -> int {
            const std::string prefix = std::string(kind) + ":" + n + ":";
            if (spec.compare(0, prefix.size(), prefix) != 0) return -1;
            const std::string k = spec.substr(prefix.size());
            if (k.empty() || k.size() > 5 ||
                k.find_first_not_of("0123456789") != std::string::npos) return -1;
            return std::atoi(k.c_str());
        };
        int k = -1;
        if ((k = read_index("read-stall")) > 0) {
            w.sim.stall_register_read = static_cast<int>(w.sim.register_reads) + k;
            return;
        }
        if ((k = read_index("throw-logic")) > 0) {
            w.sim.throw_register_read = static_cast<int>(w.sim.register_reads) + k;
            w.sim.throw_kind = 0;
            return;
        }
        if ((k = read_index("throw-int")) > 0) {
            w.sim.throw_register_read = static_cast<int>(w.sim.register_reads) + k;
            w.sim.throw_kind = 1;
            return;
        }
        if ((k = read_index("read-flip")) > 0) {
            w.sim.flip_register_read = static_cast<int>(w.sim.register_reads) + k;
            return;
        }
        if ((k = step("cal-stall")) > 0)
            w.sim.stall_scan_start = static_cast<int>(w.sim.scan_starts) + k;
        else if ((k = step("cal-bulk-fail")) > 0)
            w.sim.fail_bulk_of_read = static_cast<int>(w.sim.ahb_reads) + k;
        else if ((k = step("afe-flat-black")) > 0)
            w.sim.flat_black_from_read = static_cast<int>(w.sim.ahb_reads) + k;
    }
    std::string after_acquisition() override
    {
        auto& w = world();
        auto& sim = w.sim;
        w.traffic_logged = true;
        if (const char* path = std::getenv("OPTICBOOK4800_SIM_TRAFFIC_LOG")) {
            std::uint64_t hash = 1469598103934665603ull;      // FNV-1a
            std::size_t entries = 0;
            for (std::size_t i = w.log_mark; i < sim.log.size(); ++i, ++entries)
                for (const char c : sim.log[i] + "\n")
                    hash = (hash ^ static_cast<unsigned char>(c)) * 1099511628211ull;
            if (FILE* file = std::fopen(path, "a")) {
                std::fprintf(file, "%u %zu %016llx %zu %016llx\n", w.acquisitions, entries,
                             static_cast<unsigned long long>(hash), w.transcript.calls(),
                             static_cast<unsigned long long>(w.transcript.hash()));
                std::fclose(file);
            }
        }
        if (!sim.hazards.empty()) return "synthetic GL845 hazard: " + sim.hazards.front();
        return std::string();
    }
    SimClockSource clock_;
};

/** Descriptor-level presence: the simulated scanner is listed while powered. */
inline bool device_present() { return sim_powered(); }

constexpr const char* kModel = "OpticBook 4800 (SIMULATION, no hardware)";

} // namespace simulation
} // namespace opticbook4800

#endif
