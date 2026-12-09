// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_SCAN_JOURNAL_H
#define BACKEND_OPTICBOOK4800_SCAN_JOURNAL_H

/** @file @brief Exclusive scanner lock, optional diagnostic log and live session. */
#include "opticbook4800_log.h"
#include "opticbook4800_scan_timeline.h"
#include "opticbook4800_session_event.h"
#include <string>
#include <stdexcept>

namespace opticbook4800 {

/** @brief Records an in-memory transition before a motor-capable command. */
class ScanMotionJournal {
public:
    virtual ~ScanMotionJournal() = default;
    /** False refuses the associated command. Diagnostic I/O is not a prerequisite. */
    virtual bool record(SessionEvent event) noexcept = 0;
};

extern const char* const kStateDirectory;

class ScannerLockBusy : public std::runtime_error {
public:
    ScannerLockBusy() : std::runtime_error("Scanner already locked by another process") {}
};

/**
 * @brief Mandatory exclusive lock, independent of all diagnostic files.
 *
 * Production opens the installer-provisioned root-owned scanner.lock in a
 * root-owned directory. Ordinary users open it read-only; exclusive flock
 * does not require write access on local Linux filesystems. Never creates
 * or replaces the production inode. The private fixture layout is for offline tests.
 * @throws ScannerLockBusy If the inode is already locked.
 * @throws std::runtime_error On missing, insecure or inaccessible lock.
 */
class ScannerLock final {
public:
    explicit ScannerLock(const char* path, bool private_fixture = false);
    ~ScannerLock();
    ScannerLock(const ScannerLock&) = delete;
    ScannerLock& operator=(const ScannerLock&) = delete;
    int directory() const noexcept { return directory_; }
private:
    int directory_ = -1;
    int fd_ = -1;
};

/** @brief Best-effort diagnostic log, rotated only under ScannerLock.
 * Production prefers the separate group-writable logs directory, otherwise
 * an owner-only directory under XDG_STATE_HOME (default ~/.local/state).
 * The lock path itself is never writable by ordinary scanner users. It receives the
 * timestamped lines of the logger (opticbook4800_log.h) while a ScanJournal
 * is alive. Failure to open or write it never denies a scan.
 */
class DiagnosticLog final : public logging::FileSink {
public:
    explicit DiagnosticLog(int directory, bool private_fixture = false) noexcept;
    ~DiagnosticLog() override;
    DiagnosticLog(const DiagnosticLog&) = delete;
    DiagnosticLog& operator=(const DiagnosticLog&) = delete;
    /** Appends one complete line; the first write error closes the file and is reported once. */
    void append(const std::string& entry) noexcept override;
    /** True while the file is open: lines sent to it are persisted. */
    bool is_open() const noexcept { return fd_ >= 0; }
private:
    int fd_ = -1;
};

/** @brief One exclusively locked operation with process-local provenance.
 * The material admission checks, not persisted history, authorize
 * acquisition/recovery. All state below is lost when the process exits.
 */
class ScanJournal final : public ScanMotionJournal {
public:
    class SessionState {
        friend class ScanJournal;
        SessionEvent last = SessionEvent::NONE;
        bool lock_stop = false;
        bool recovery_stop = false;
        bool recovery_since_scan = false;
    };

    /**
     * @param path Installer-provisioned lock directory.
     * @param session Process-local provenance, which must outlive the operation.
     * @param fresh_session Offline fixture only: reset provenance under the lock.
     * @param private_fixture Offline owner-only directory, not a hardware option.
     */
    ScanJournal(const char* path, SessionState& session, bool fresh_session = false,
                bool private_fixture = false);
    ~ScanJournal();
    ScanJournal(const ScanJournal&) = delete;
    ScanJournal& operator=(const ScanJournal&) = delete;

    /** True after a recovery attempt until a scan or cancellation rests. */
    bool recovery_since_scan() const { return session_.recovery_since_scan; }
    /** Whether the in-memory transition allows fresh material admission. */
    bool clear_to_start() const;
    /** Last recorded transition; SessionEvent::NONE before the first one. */
    SessionEvent last_state() const { return session_.last; }
    /** Whether lines logged now reach the persistent scanner.log. */
    bool log_available() const noexcept { return diagnostic_.is_open(); }
    bool motor_event_recorded() const { return motor_event_; }
    bool lock_homed_recorded() const { return lock_homed_; }
    /** Prior LockPosition stop: keeping the origin also requires fresh idle E1. */
    bool carriage_at_lock_stop() const { return session_.lock_stop; }
    /** A recovery stop without subsequent motor power; not position proof. */
    bool carriage_at_recovery_stop() const { return session_.recovery_stop; }

    /**
     * Milestones of the current request, fed by record(). Owned by the journal
     * because the journal lives exactly as long as one request holds the lock.
     */
    ScanTimeline& timeline() noexcept { return timeline_; }
    const ScanTimeline& timeline() const noexcept { return timeline_; }

    /**
     * @brief Update process-local provenance and log the transition (component
     *        `session`; ERROR for UNCERTAIN-class events, WARN for refusals).
     * @param event A transition other than SessionEvent::NONE.
     * @return False for NONE or on failure to update in-memory state.
     * Diagnostic failure cannot cause a false return.
     */
    bool record(SessionEvent event) noexcept override;

private:
    ScannerLock scanner_lock_;
    DiagnosticLog diagnostic_;
    SessionState& session_;
    ScanTimeline timeline_;
    bool writable_ = true;
    bool motor_event_ = false;
    bool lock_homed_ = false;
};

} // namespace opticbook4800
#endif // BACKEND_OPTICBOOK4800_SCAN_JOURNAL_H
