// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/** @file @brief Mandatory filesystem exclusion and optional session diagnostics. */
#include "opticbook4800_exception_report.h"
#include "opticbook4800_scan_journal.h"
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

namespace opticbook4800 {
namespace {
// Software policy: rotate optional diagnostics at 512 KiB; the
// scanner lock inode is independent and never rotated.
constexpr off_t kRotateBytes = 512 * 1024;
constexpr char kLockName[] = "scanner.lock";

// Software policy: severity only helps reading the log (grep ' ERROR ');
// it never influences a decision. Unlisted events are ordinary transitions.
logging::Level event_level(SessionEvent event)
{
    if (event == SessionEvent::UNCERTAIN || event == SessionEvent::POSITION_UNVERIFIED ||
        event == SessionEvent::E1_FAILED)
        return logging::Level::Error;
    if (event == SessionEvent::ABORTED_PREPOWER || event == SessionEvent::LOCK_ABORTED ||
        event == SessionEvent::RECOVERY_REFUSED_PREPOWER ||
        event == SessionEvent::NOTE_FEEDFSH_NOT_SEEN)
        return logging::Level::Warning;
    return logging::Level::Info;
}

void ensure(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

void move_archive(int directory, const char* from, const char* to)
{
    if (::renameat(directory, from, directory, to) != 0 && errno != ENOENT)
        throw std::runtime_error("Cannot rotate diagnostic log");
}

bool valid_log(int fd, gid_t group, bool owner_only, struct stat& st)
{
    return ::fstat(fd, &st) == 0 && S_ISREG(st.st_mode) && st.st_nlink == 1 &&
           (owner_only ? (st.st_uid == ::geteuid() && (st.st_mode & 077) == 0) :
                      (st.st_gid == group && (st.st_mode & 007) == 0));
}

int open_log(int directory, gid_t group, bool owner_only, struct stat& st)
{
    constexpr int flags = O_WRONLY | O_APPEND | O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC;
    const mode_t mode = owner_only ? 0600u : 0660u;

    // Do not chmod a pre-existing group-controlled inode. Set exact
    // permissions on newly created files, independently of the caller's umask.
    int fd = ::openat(directory, "scanner.log", flags | O_CREAT | O_EXCL, mode);
    if (fd >= 0) {
        if (!valid_log(fd, group, owner_only, st) || ::fchmod(fd, mode) != 0) {
            ::close(fd);
            return -1;
        }
    } else if (errno == EEXIST) {
        fd = ::openat(directory, "scanner.log", flags);
        if (fd >= 0 && !valid_log(fd, group, owner_only, st)) {
            ::close(fd);
            fd = -1;
        }
    }

    return fd;
}

// Only an ordinary process may use its own environment for diagnostics.
// This path never participates in the mandatory scanner lock or admission.
int private_log_directory()
{
    if (::geteuid() == 0 || ::geteuid() != ::getuid() || ::getegid() != ::getgid())
        return -1;
    const char* base = std::getenv("XDG_STATE_HOME");
    std::string path;
    if (base && base[0] == '/') {
        path = base;
    } else {
        const char* home = std::getenv("HOME");
        if (!home || home[0] != '/') return -1;
        path = std::string(home) + "/.local/state";
    }
    path += "/opticbook4800";
    // Create missing XDG parents as the unprivileged user. Existing parent
    // symlinks are allowed (e.g. a relocated home), not the final directory.
    for (std::size_t end = path.find('/', 1); end != std::string::npos;
         end = path.find('/', end + 1)) {
        if (::mkdir(path.substr(0, end).c_str(), 0700) != 0 && errno != EEXIST)
            return -1;
    }
    if (::mkdir(path.c_str(), 0700) != 0 && errno != EEXIST) return -1;
    int fd = ::open(path.c_str(), O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
    struct stat st{};
    if (fd >= 0 && (::fstat(fd, &st) != 0 || st.st_uid != ::geteuid() ||
                    (st.st_mode & 0777) != 0700)) {
        ::close(fd);
        fd = -1;
    }
    return fd;
}

int open_rotating_log(int logs, bool private_log)
{
    struct stat dir{}, st{};
    if (::fstat(logs, &dir) != 0) return -1;
    int fd = open_log(logs, dir.st_gid, private_log, st);
    if (fd >= 0 && st.st_size >= kRotateBytes) {
        ::close(fd);
        move_archive(logs, "scanner.log.2", "scanner.log.3");
        move_archive(logs, "scanner.log.1", "scanner.log.2");
        move_archive(logs, "scanner.log", "scanner.log.1");
        fd = open_log(logs, dir.st_gid, private_log, st);
    }
    return fd;
}
}

const char* const kStateDirectory = "/var/lib/opticbook4800";

ScannerLock::ScannerLock(const char* path, bool private_fixture)
{
    directory_ = ::open(path, O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
    ensure(directory_ >= 0, "Missing or inaccessible trusted scanner lock directory");
    try {
        struct stat dir{}, st{};
        ensure(::fstat(directory_, &dir) == 0, "Cannot inspect lock directory");
        const bool trusted = private_fixture ?
            (std::strcmp(path, kStateDirectory) != 0 && dir.st_uid == ::geteuid() &&
             (dir.st_mode & 0777) == 0700) :
            (dir.st_uid == 0 && (dir.st_mode & 07777) == 0755);
        ensure(trusted, "Insecure scanner lock directory");

        // No O_CREAT in production: a missing lock is an installation
        // error, not permission to create another locking domain.
        fd_ = ::openat(directory_, kLockName,
                       O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC |
                       (private_fixture ? (O_RDWR | O_CREAT) : O_RDONLY), 0600);

        ensure(fd_ >= 0 && ::fstat(fd_, &st) == 0 && S_ISREG(st.st_mode) &&
               st.st_nlink == 1 &&
               (private_fixture ? (st.st_uid == ::geteuid() && (st.st_mode & 077) == 0) :
                (st.st_uid == 0 && st.st_gid == dir.st_gid && (st.st_mode & 07777) == 0644)),
               "Missing, inaccessible or insecure scanner.lock; check installation");

        // Local Linux filesystems support exclusive flock on a read-only fd.
        if (::flock(fd_, LOCK_EX | LOCK_NB) != 0) {
            if (errno == EWOULDBLOCK || errno == EAGAIN) throw ScannerLockBusy();
            throw std::runtime_error("Cannot acquire scanner lock");
        }
    } catch (...) {
        if (fd_ >= 0) ::close(fd_);
        ::close(directory_);
        throw;
    }
}

ScannerLock::~ScannerLock()
{
    ::close(fd_);
    ::close(directory_);
}

DiagnosticLog::DiagnosticLog(int directory, bool private_fixture) noexcept
{
    int logs = directory;
    if (!private_fixture) {
        logs = ::openat(directory, "logs", O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
        struct stat parent{}, dir{};
        if (logs >= 0 && (::fstat(directory, &parent) != 0 || ::fstat(logs, &dir) != 0 ||
            dir.st_uid != 0 || dir.st_gid != parent.st_gid || (dir.st_mode & 07777) != 02770)) {
            ::close(logs);
            logs = -1;
        }
    }

    if (logs >= 0) {
        try { fd_ = open_rotating_log(logs, private_fixture); }
        catch (...) {} // Diagnostic failures never deny admission.
        if (!private_fixture) ::close(logs);
    }
    if (fd_ < 0 && !private_fixture) {
        try {
            logs = private_log_directory();
            if (logs >= 0) {
                try { fd_ = open_rotating_log(logs, true); }
                catch (...) {}
                ::close(logs);
            }
        } catch (...) {} // Optional diagnostics, including allocation failure.
    }

    // Not yet attached to the logger: console only.
    if (fd_ < 0)
        logging::log(logging::Level::Warning, "log",
                     "scanner.log unavailable; continuing without a persistent log");
}

DiagnosticLog::~DiagnosticLog()
{
    if (fd_ >= 0) ::close(fd_);
}

void DiagnosticLog::append(const std::string& entry) noexcept
{
    if (fd_ < 0) return;
    if (::write(fd_, entry.data(), entry.size()) != static_cast<ssize_t>(entry.size())) {
        ::close(fd_); fd_ = -1;
        // Called under the logger's mutex: report directly, never through log().
        std::fprintf(stderr, "opticbook4800: WARN log: scanner.log append failed; "
                             "continuing without a persistent log\n");
    }
}

ScanJournal::ScanJournal(const char* path, SessionState& session, bool fresh_session,
                         bool private_fixture)
    : scanner_lock_(path, private_fixture),
      diagnostic_(scanner_lock_.directory(), private_fixture), session_(session)
{
    if (fresh_session) session = SessionState{};
    logging::attach_file(&diagnostic_);
}

ScanJournal::~ScanJournal()
{
    logging::detach_file(&diagnostic_);
}

bool ScanJournal::clear_to_start() const
{
    switch (session_.last) {
    case SessionEvent::NONE:
    case SessionEvent::SCAN_RESTED:
    case SessionEvent::CANCEL_RESTED:
    case SessionEvent::ABORTED_PREPOWER:
    case SessionEvent::LOCK_RESTED:
    case SessionEvent::RECOVERY_HOMED:
    case SessionEvent::HOME_COLD_OBSERVED:
        return true;
    default:
        return false;
    }
}

bool ScanJournal::record(SessionEvent event) noexcept
{
    if (!writable_ || event == SessionEvent::NONE) return false;
    try {
        // Preserve the standard backend's transitions without replaying disk history.
        session_.last = event;
        const bool powers_motor = event == SessionEvent::SESSION_POWERED ||
                                  event == SessionEvent::LOCK_POWER;
        if (powers_motor) motor_event_ = true;
        if (event == SessionEvent::LOCK_HOMED || event == SessionEvent::LOCK_SHALLOW_HOMED) {
            motor_event_ = false;
            lock_homed_ = true;
            session_.lock_stop = true;
        } else if (powers_motor || event == SessionEvent::RECOVERY_POWER ||
                   event == SessionEvent::HOME_COLD_OBSERVED) {
            session_.lock_stop = false;
        }

        if (event == SessionEvent::RECOVERY_HOMED) session_.recovery_stop = true;
        else if (powers_motor || event == SessionEvent::RECOVERY_POWER)
            session_.recovery_stop = false;
        if (event == SessionEvent::RECOVERY_POWER || event == SessionEvent::HOME_COLD_OBSERVED)
            session_.recovery_since_scan = true;
        if (event == SessionEvent::SCAN_RESTED || event == SessionEvent::CANCEL_RESTED)
            session_.recovery_since_scan = false;
        logging::log(event_level(event), "session", event_name(event));
        timeline_.note(event, ScanTimeline::Clock::now());
        return true;
    } catch (...) {
        diagnostics::note_unless_refusal("session", OPTICBOOK4800_SITE);
        writable_ = false;
        return false;
    }
}

} // namespace opticbook4800
