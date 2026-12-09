// SPDX-License-Identifier: GPL-2.0-or-later

/** @file @brief Exclusion, optional diagnostics and in-memory provenance. */
#include "../../sane/backend/opticbook4800/opticbook4800_scan_journal.h"
#include <fstream>
#include <iostream>
#include <sys/stat.h>
#include <unistd.h>

using namespace opticbook4800;

namespace {
void check(bool condition, const char* why)
{
    if (!condition) throw std::runtime_error(why);
}
bool exists(const std::string& path)
{
    struct stat st{};
    return ::lstat(path.c_str(), &st) == 0;
}
}

int main(int argc, char** argv)
{
    try {
        if (argc == 3 && std::string(argv[2]) == "production") {
            ScannerLock held(argv[1]);
            DiagnosticLog log(held.directory());
            log.append("GROUP_TEST\n");
            std::cout << (log.is_open() ? "LOG_AVAILABLE\n" : "LOG_UNAVAILABLE\n");
            return 0;
        }
        check(argc == 2, "directory required");
        const std::string root(argv[1]);
        const std::string log = root + "/scanner.log";
        const std::string lock = root + "/scanner.lock";
        ScanJournal::SessionState session;
        {
            ScanJournal journal(root.c_str(), session, false, true);
            check(journal.record(SessionEvent::RECOVERY_POWER) && journal.record(SessionEvent::UNCERTAIN) &&
                  journal.recovery_since_scan() && !journal.clear_to_start(),
                  "recovery attempt did not latch");
            bool busy = false;
            try { ScannerLock other(root.c_str(), true); }
            catch (const ScannerLockBusy&) { busy = true; }
            check(busy, "lock allowed concurrent use");
        }
        {
            std::ofstream file(log, std::ios::trunc);
            file << std::string(512 * 1024, 'x');
        }
        {
            ScanJournal journal(root.c_str(), session, false, true);
            check(exists(log + ".1") && journal.recovery_since_scan() &&
                  !journal.clear_to_start(), "log rotation changed session");
            check(journal.record(SessionEvent::CANCEL_RESTED) && !journal.recovery_since_scan() &&
                  journal.clear_to_start(), "cancelled rested scan did not reset latch");
        }
        for (int n = 0; n < 4; ++n) {
            { std::ofstream file(log, std::ios::trunc); file << std::string(512 * 1024, 'x'); }
            ScanJournal journal(root.c_str(), session, false, true);
            check(journal.record(SessionEvent::SCAN_RESTED), "rotated diagnostics blocked session");
        }
        check(exists(log + ".3") && !exists(log + ".4"), "rotation bound");
        {
            ScanJournal::SessionState fresh;
            ScanJournal journal(root.c_str(), fresh, false, true);
            check(journal.last_state() == SessionEvent::NONE, "new process replayed diagnostics");
        }
        check(::unlink(log.c_str()) == 0 && ::mkdir(log.c_str(), 0700) == 0,
              "cannot make unavailable log");
        {
            ScanJournal journal(root.c_str(), session, false, true);
            check(journal.record(SessionEvent::LOCK_HOMED) && journal.record(SessionEvent::LOCK_RESTED) &&
                  journal.carriage_at_lock_stop(), "unavailable log blocked live session");
        }
        check(::rmdir(log.c_str()) == 0 &&
              ::symlink(lock.c_str(), log.c_str()) == 0, "log symlink fixture");
        {
            ScanJournal journal(root.c_str(), session, false, true);
            check(journal.record(SessionEvent::SCAN_RESTED), "log symlink blocked operation");
        }
        struct stat info{};
        check(::stat(lock.c_str(), &info) == 0 && info.st_size == 0,
              "log path wrote into lock");
        check(::chmod(lock.c_str(), 0666) == 0, "wrong mode fixture");
        bool denied = false;
        try { ScannerLock insecure(root.c_str(), true); }
        catch (const std::runtime_error&) { denied = true; }
        check(denied, "insecure lock opened");
        check(::chmod(lock.c_str(), 0600) == 0 &&
              ::link(lock.c_str(), (root + "/alias").c_str()) == 0, "hardlink fixture");
        denied = false;
        try { ScannerLock insecure(root.c_str(), true); }
        catch (const std::runtime_error&) { denied = true; }
        check(denied, "aliased lock opened");
        std::cout << "JOURNAL_ROTATION_OK\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
