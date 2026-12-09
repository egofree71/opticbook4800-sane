// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Offline fault/restart checks through the actual SANE entry points.
 *
 * Only linked to the simulation backend and failing libusb stubs. A separate
 * test process may be killed while the synthetic main transfer is pending.
 */
#include <sane/sane.h>
#include "scanner_log_events.h"
#include <cstdlib>
#include <fcntl.h>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <cstring>
#include <thread>
#include <chrono>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

extern "C" {
SANE_Status sane_opticbook4800_init(SANE_Int*, SANE_Auth_Callback);
void sane_opticbook4800_exit();
SANE_Status sane_opticbook4800_open(SANE_String_Const, SANE_Handle*);
SANE_Status sane_opticbook4800_start(SANE_Handle);
SANE_Status sane_opticbook4800_read(SANE_Handle, SANE_Byte*, SANE_Int, SANE_Int*);
const SANE_Option_Descriptor* sane_opticbook4800_get_option_descriptor(SANE_Handle, SANE_Int);
SANE_Status sane_opticbook4800_control_option(SANE_Handle, SANE_Int, SANE_Action, void*, SANE_Int*);
void sane_opticbook4800_close(SANE_Handle);
}

namespace {
std::string lock_path;
void check(bool ok, const char* message)
{
    if (!ok) throw std::runtime_error(message);
}

/** Raw bytes of a file, used for rotation sizes. */
std::string raw_contents(const std::string& path)
{
    std::ifstream file(path, std::ios::binary);
    std::ostringstream out;
    out << file.rdbuf();
    return out.str();
}

/** Session events recorded in scanner.log, one per line. */
std::string contents(const std::string& path)
{
    return scanner_log::session_events(path);
}

SANE_Word word(SANE_Handle handle, const char* name)
{
    for (SANE_Int i = 1; ; ++i) {
        const auto* d = sane_opticbook4800_get_option_descriptor(handle, i);
        check(d != nullptr, "missing status option");
        if (!d->name || std::strcmp(d->name, name) != 0) continue;
        SANE_Word value = -1;
        check(sane_opticbook4800_control_option(handle, i, SANE_ACTION_GET_VALUE,
                                               &value, nullptr) == SANE_STATUS_GOOD, "status read failed");
        return value;
    }
}

void scan(SANE_Handle handle, SANE_Status expected)
{
    check(sane_opticbook4800_start(handle) == SANE_STATUS_GOOD, "worker start failed");
    SANE_Byte buffer[65536];
    SANE_Int got = 0;
    SANE_Status status;
    std::size_t total = 0;
    while ((status = sane_opticbook4800_read(handle, buffer, sizeof buffer, &got)) ==
           SANE_STATUS_GOOD) total += static_cast<std::size_t>(got);
    check(status == expected && got == 0, "unexpected terminal read status");
    check(total == (expected == SANE_STATUS_EOF ? 2550u * 3510 * 3 : 0u),
          "incorrect byte count, or a failed frame was exposed");
    // EOF is an image boundary, not a journal/USB release boundary.
    // Wait for the exclusive scan lock before examining terminal records.
    const int fd = ::open(lock_path.c_str(), O_RDWR | O_CLOEXEC);
    check(fd >= 0 && ::flock(fd, LOCK_EX) == 0, "waiting for worker release");
    ::close(fd);
}
}

int main(int argc, char** argv)
{
    try {
        check(argc == 3, "Expected state directory and scenario");
        const std::string root(argv[1]), scenario(argv[2]);
        const std::string path = root + "/scanner.log";
        lock_path = root + "/scanner.lock";
        check(setenv("OPTICBOOK4800_SIM_STATE_DIR", root.c_str(), 1) == 0, "state environment");
        SANE_Handle handle = nullptr;
        check(sane_opticbook4800_init(nullptr, nullptr) == SANE_STATUS_GOOD &&
              sane_opticbook4800_open("opticbook4800", &handle) == SANE_STATUS_GOOD,
              "open simulation");
        if (scenario == "preflight") {
            scan(handle, SANE_STATUS_EOF);
            const auto rested = contents(path);
            check(setenv("OPTICBOOK4800_SIM_FAULT", "preflight-stall:2", 1) == 0,
                  "fault environment");
            scan(handle, SANE_STATUS_IO_ERROR);
            check(contents(path) == rested, "read-only failure erased rested provenance");
            // Read-only inspection is performed anew; no automatic USB retry.
            scan(handle, SANE_STATUS_EOF);
            check(contents(path).substr(rested.size()).find("BEGIN_SCAN\nE1_REAPPLY\n") == 0,
                  "warm scan after read-only failure was not reused");
        } else if (scenario == "busy") {
            const auto before = contents(path);
            const int fd = ::open((root + "/scanner.lock").c_str(),
                                  O_RDWR | O_CREAT | O_CLOEXEC, 0600);
            check(fd >= 0 && ::flock(fd, LOCK_EX | LOCK_NB) == 0, "test lock failed");
            check(sane_opticbook4800_start(handle) == SANE_STATUS_DEVICE_BUSY,
                  "scanner lock contention not reported as busy");
            check(contents(path) == before, "busy start changed journal");
            ::close(fd);
            scan(handle, SANE_STATUS_EOF);
        } else if (scenario == "fresh-cold") {
            const auto before = contents(path);
            scan(handle, SANE_STATUS_EOF);
            check(contents(path).find(before) == 0, "old diagnostic history was changed");
        } else if (scenario == "deep-count-fail") {
            check(setenv("OPTICBOOK4800_SIM_FAULT", "lock-fail:1", 1) == 0, "fault fixture");
            scan(handle, SANE_STATUS_IO_ERROR);
            const auto failed = contents(path);
            check(failed.find("UNCERTAIN\n") != std::string::npos &&
                  failed.find("LOCK_SHALLOW_HOMED\n") == std::string::npos &&
                  failed.find("SESSION_POWERED\n") == std::string::npos,
                  "deep count stop was incorrectly accepted");
        } else if (scenario == "fresh-warm" || scenario == "shallow-home") {
            if (scenario == "shallow-home")
                check(setenv("OPTICBOOK4800_SIM_COLD_SHALLOW_HOME", "1", 1) == 0,
                      "shallow HOME fixture");
            scan(handle, SANE_STATUS_EOF);
            const auto first = contents(path);
            check(first.find("SCAN_RESTED\n") != std::string::npos &&
                  (first.find("LOCK_SHALLOW_HOMED\n") != std::string::npos) ==
                      (scenario == "shallow-home"), "wrong first referencing outcome");
            // Drop backend provenance, not the synthetic device's registers.
            sane_opticbook4800_close(handle);
            check(setenv("OPTICBOOK4800_SIM_FRESH_SESSION", "1", 1) == 0 &&
                  ::unlink(path.c_str()) == 0 &&
                  sane_opticbook4800_open("opticbook4800", &handle) == SANE_STATUS_GOOD,
                  "fresh frontend setup");
            scan(handle, SANE_STATUS_EOF);
            const auto second = contents(path);
            check(second.find("E1_REAPPLY\n") != std::string::npos &&
                  second.find("LOCK_HOMED\n") != std::string::npos &&
                  second.find("SCAN_RESTED\n") != std::string::npos &&
                  second.find("BEGIN_RECOVERY\n") == std::string::npos,
                  "warm hardware signature not reused without history");
        } else if (scenario == "cold-home" || scenario == "no-history" ||
                   scenario == "corrupt-log" || scenario == "unavailable-log" ||
                   scenario == "rotate-log") {
            // The simulator starts at a fixed cold position; no historic
            // Linux scan or recovery record is needed to admit it.
            if (scenario != "cold-home")
                check(setenv("OPTICBOOK4800_SIM_COLD_OFF_HOME", "1", 1) == 0, "off HOME fixture");
            if (scenario == "corrupt-log" || scenario == "cold-home") {
                { std::ofstream file(root + "/scan300-trial.journal"); file << "invalid legacy bytes"; }
                { std::ofstream file(path); file << "not an event stream\n"; }
                check(::chmod(path.c_str(), 0600) == 0, "diagnostic permissions");
            } else if (scenario == "unavailable-log") {
                check(::mkdir(path.c_str(), 0700) == 0, "make diagnostic path unavailable");
            } else if (scenario == "rotate-log") {
                { std::ofstream file(path); file << std::string(600 * 1024, 'x'); }
                check(::chmod(path.c_str(), 0600) == 0, "diagnostic permissions");
            }
            scan(handle, SANE_STATUS_EOF);
            if (scenario != "unavailable-log") {
                const auto text = contents(path);
                check(text.find("LOCK_HOMED\n") != std::string::npos &&
                      text.find("SCAN_RESTED\n") != std::string::npos,
                      "ordinary referencing did not complete");
                check((text.find("RECOVERY_REV_SENT\n") != std::string::npos) ==
                      (scenario != "cold-home"), "wrong recovery admission");
            }
            if (scenario == "rotate-log")
                check(raw_contents(path + ".1").size() == 600 * 1024, "diagnostic rotation failed");
            // Removing the diagnostic log cannot remove the current session state.
            if (scenario != "unavailable-log") check(::unlink(path.c_str()) == 0, "remove log");
            scan(handle, SANE_STATUS_EOF);
        } else if (scenario == "recovery" || scenario == "recovery-fail" || scenario == "recurrence") {
            const std::string power = root + "/power";
            { std::ofstream file(power); file << "on 0\n"; }
            check(setenv("OPTICBOOK4800_SIM_POWER_FILE", power.c_str(), 1) == 0 &&
                  setenv("OPTICBOOK4800_SIM_FAULT", "main-disconnect:1", 1) == 0,
                  "recovery environment");
            scan(handle, SANE_STATUS_IO_ERROR);
            const auto interrupted = contents(path);
            scan(handle, SANE_STATUS_IO_ERROR);
            check(contents(path) == interrupted, "active recovery refusal changed journal");
            { std::ofstream file(power); file << "on 1\n"; }
            if (scenario == "recovery") {
                // An interrupted diagnostic history may be lost entirely.
                check(::unlink(path.c_str()) == 0, "delete diagnostic history");
            }
            const std::size_t offset = scenario == "recovery" ? 0 : interrupted.size();
            if (scenario == "recovery-fail")
                check(setenv("OPTICBOOK4800_SIM_FAULT", "lock-fail:3", 1) == 0,
                      "recovery failure environment");
            else if (scenario == "recurrence")
                check(setenv("OPTICBOOK4800_SIM_FAULT", "main-disconnect:4", 1) == 0,
                      "recurrent scan failure environment");
            else unsetenv("OPTICBOOK4800_SIM_FAULT");
            scan(handle, scenario == "recovery" ? SANE_STATUS_EOF : SANE_STATUS_IO_ERROR);
            const auto recovered = contents(path);
            check(recovered.find("BEGIN_RECOVERY\n", offset) != std::string::npos &&
                  recovered.find("RECOVERY_REV_SENT\n", offset) != std::string::npos,
                  "worker did not exercise the recovery executor");
            if (scenario == "recovery") {
                const auto homed = recovered.find("RECOVERY_HOMED\n", offset);
                check(homed != std::string::npos && recovered.find("LOCK_POWER\n", homed) != std::string::npos &&
                      recovered.find("SCAN_RESTED\n", homed) != std::string::npos,
                      "automatic recovery did not continue with ordinary LockPosition");
                scan(handle, SANE_STATUS_EOF);
                check(contents(path).find("LOCK_HOMED\n", recovered.size()) != std::string::npos,
                      "normal referencing not restored after resumed scan");
            } else {
                check(::unlink(path.c_str()) == 0, "delete diagnostic after failed recovery");
                check(sane_opticbook4800_start(handle) == SANE_STATUS_ACCESS_DENIED &&
                      contents(path).empty(), "failed recovery or recurrence allowed a second automatic move");
                check((recovered.find("RECOVERY_HOMED\n", offset) != std::string::npos) ==
                      (scenario == "recurrence"), "wrong recovery terminal state");
                if (scenario == "recovery-fail") {
                    // Losing all in-process memory cannot make a warm failed
                    // recovery eligible for a second motorized attempt.
                    unsetenv("OPTICBOOK4800_SIM_FAULT");
                    check(setenv("OPTICBOOK4800_SIM_FRESH_SESSION", "1", 1) == 0,
                          "fresh session fixture");
                    scan(handle, SANE_STATUS_IO_ERROR);
                    check(contents(path).empty(), "warm failed recovery was re-admitted");
                }
            }
        } else if (scenario == "kill") {
            // The parent kills this process at MAIN_SCAN_SENT, while the
            // simulator is holding the first transfer. No hardware is open.
            check(setenv("OPTICBOOK4800_SIM_FIRST_MAIN_BULK_MS", "500", 1) == 0,
                  "delay environment");
            scan(handle, SANE_STATUS_EOF);
            throw std::runtime_error("parent failed to interrupt synthetic scan");
        } else {
            // throw-logic / throw-int: a software exception (not a USB error)
            // from the 2000th register read, deep in the calibration.
            const bool software = scenario.compare(0, 6, "throw-") == 0;
            const auto fault = scenario + (scenario == "cal-bulk-fail" ? ":1:5" :
                                           software ? ":1:2000" : ":1");
            check(setenv("OPTICBOOK4800_SIM_FAULT", fault.c_str(), 1) == 0, "fault environment");
            scan(handle, scenario == "return-fail" ? SANE_STATUS_EOF : SANE_STATUS_IO_ERROR);
            if (scenario == "return-fail") {
                const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
                while (word(handle, "scan-busy")) {
                    check(std::chrono::steady_clock::now() < deadline, "worker release timeout");
                    std::this_thread::yield();
                }
                check(word(handle, "last-cycle-failed") == SANE_TRUE,
                      "valid image hid late return failure");
            }
            const auto before = contents(path);
            const std::string suffix = "POSITION_UNVERIFIED\nUNCERTAIN\n";
            check(before.size() >= suffix.size() &&
                  before.compare(before.size() - suffix.size(), suffix.size(), suffix) == 0,
                  "powered fault not marked uncertain");
            if (software)
                check(raw_contents(path).find(" ERROR usb: Exception ") != std::string::npos,
                      "the software exception was not persisted with its type");
            else
                check(raw_contents(path).find("Exception ") == std::string::npos,
                      "a USB or guard failure was reported as an exception");
            scan(handle, SANE_STATUS_IO_ERROR); // same uncertain warm controller

            check(contents(path) == before, "blocked start changed journal");
            // The refusal changes no session state but must leave a persistent trace.
            check(raw_contents(path).find(": Active or unrecognized session") != std::string::npos &&
                  raw_contents(path).find("ERROR scan: Result IO_ERROR (") != std::string::npos,
                  "blocked start left no trace in scanner.log");
        }
        sane_opticbook4800_close(handle);
        sane_opticbook4800_exit();
        std::cout << "ROBUSTNESS_FRONTEND_OK " << scenario << '\n';
        return 0;
    } catch (const std::exception& error) {
        sane_opticbook4800_exit();
        std::cerr << error.what() << '\n';
        return 1;
    }
}
