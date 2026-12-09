// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_LOG_H
#define BACKEND_OPTICBOOK4800_LOG_H

/**
 * @file
 * @brief Leveled diagnostic output shared by the whole backend.
 *
 * Console output goes to stderr according to verbosity. While a ScanJournal
 * holds the scanner lock, persistent output goes to `scanner.log` with a
 * timestamp and the process id.
 *
 * Console line:   `opticbook4800: LEVEL component: text`
 * Log file line:  `2026-11-29T13:50:12.345+0100 <pid> LEVEL component: text`
 *
 * `SANE_DEBUG_OPTICBOOK4800=N` selects the console verbosity (SANE style):
 * 0 errors only, 1 + warnings (default, also for an empty or malformed
 * value), 2 + information, 3 + debug (register dumps). The console is thus
 * silent while the scanner works normally. The log file always records at
 * least the information level, because it is the only trace left after a
 * failed scan.
 *
 * Errors are shown at every setting. Everything that needs the operator's
 * immediate attention (an uncertain carriage or lamp state, a motor that did
 * not stop, a refused or failed recovery) is therefore reported as an error.
 *
 * This module never touches the scanner and cannot change a USB request,
 * its order or a pause. It is header-only so that every offline test
 * harness can compile any single backend source without extra link inputs.
 */

#include <ctime>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <ostream>
#include <streambuf>
#include <string>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>

namespace opticbook4800 {
namespace logging {

/** Severity, most severe first; a line is shown when its level <= the threshold. */
enum class Level { Error = 0, Warning = 1, Info = 2, Debug = 3 };

/** Persistent destination written under the scanner lock (see DiagnosticLog). */
class FileSink {
public:
    virtual ~FileSink() = default;
    /** Appends one complete, newline-terminated line. Must not throw or log. */
    virtual void append(const std::string& line) noexcept = 0;
};

namespace detail {

inline const char* level_name(Level level) noexcept
{
    switch (level) {
    case Level::Error:   return "ERROR";
    case Level::Warning: return "WARN";
    case Level::Info:    return "INFO";
    case Level::Debug:   return "DEBUG";
    }
    return "INFO";
}

/** Parses SANE_DEBUG_OPTICBOOK4800; unset, empty or malformed selects Warning. */
inline Level level_from_environment() noexcept
{
    const char* text = std::getenv("SANE_DEBUG_OPTICBOOK4800");
    if (!text || !*text) return Level::Warning;
    char* end = nullptr;
    const long value = std::strtol(text, &end, 10);
    if (*end != '\0') return Level::Warning;
    if (value <= 0) return Level::Error;
    if (value >= 3) return Level::Debug;
    return static_cast<Level>(value);
}

struct State {
    std::mutex mutex;
    Level console = level_from_environment();
    FileSink* file = nullptr;
};

inline State& state()
{
    static State instance;
    return instance;
}

/** Local time with offset, e.g. 2026-11-29T13:50:12.345+0100. */
inline std::string timestamp()
{
    struct timespec now{};
    ::clock_gettime(CLOCK_REALTIME, &now);
    struct tm local{};
    ::localtime_r(&now.tv_sec, &local);
    char date[32], zone[8], text[64];
    std::strftime(date, sizeof date, "%Y-%m-%dT%H:%M:%S", &local);
    std::strftime(zone, sizeof zone, "%z", &local);
    std::snprintf(text, sizeof text, "%s.%03ld%s", date,
                  static_cast<long>(now.tv_nsec / 1000000), zone);
    return text;
}

/** Emits one line; @p console and @p file select the destinations. */
inline void emit(Level level, const char* component, const std::string& line,
                 bool console, bool file) noexcept
{
    try {
        State& s = state();
        std::lock_guard<std::mutex> lock(s.mutex);
        const char* name = level_name(level);
        if (console && level <= s.console)
            std::fprintf(stderr, "opticbook4800: %s %s: %s\n", name, component, line.c_str());
        // The log file keeps at least the information level whatever the console asks.
        const Level file_level = s.console > Level::Info ? s.console : Level::Info;
        if (file && s.file && level <= file_level)
            s.file->append(timestamp() + ' ' + std::to_string(static_cast<long>(::getpid())) +
                           ' ' + name + ' ' + component + ": " + line + '\n');
    } catch (...) {
        // Diagnostics must never alter control flow.
    }
}

/** Splits @p text into lines (empty lines are dropped) and emits each. */
inline void emit_lines(Level level, const char* component, const std::string& text,
                       bool console, bool file) noexcept
{
    try {
        std::size_t begin = 0;
        while (begin <= text.size()) {
            std::size_t end = text.find('\n', begin);
            if (end == std::string::npos) end = text.size();
            if (end > begin) emit(level, component, text.substr(begin, end - begin), console, file);
            begin = end + 1;
        }
    } catch (...) {
    }
}

} // namespace detail

/** Console verbosity currently selected by the environment. */
inline Level console_level() { return detail::state().console; }

/** Reports @p text (one or more lines) to the console and, if attached, the log file. */
inline void log(Level level, const char* component, const std::string& text) noexcept
{
    detail::emit_lines(level, component, text, true, true);
}

/**
 * Reports one line, @p prefix followed by @p text, and never needs more
 * memory than the call already holds.
 *
 * For error handlers, which run when an allocation may just have failed:
 * log() takes a std::string, whose construction can throw. If building the
 * line fails, an error is still written straight to stderr (stdio needs no
 * allocation there); lines of other levels are dropped. Under such memory
 * exhaustion the persistent file may also miss the line, because its
 * timestamp is a std::string too.
 *
 * Line breaks in the arguments are written as spaces: one call is one record.
 */
inline void log_text(Level level, const char* component, const char* text,
                     const char* prefix = "") noexcept
{
    try {
        std::string line(prefix);
        line += text;
        for (char& c : line)
            if (c == '\n' || c == '\r') c = ' ';
        detail::emit(level, component, line, true, true);
    } catch (...) {
        if (level == Level::Error)
            std::fprintf(stderr, "opticbook4800: ERROR %s: %s%s\n", component, prefix, text);
    }
}

/**
 * Writes @p text to the log file only. For facts that a higher layer reports
 * on the console itself but that must also survive in the persistent log.
 */
inline void persist(Level level, const char* component, const std::string& text) noexcept
{
    detail::emit_lines(level, component, text, false, true);
}

/** Starts writing to @p sink; replaces a previous sink. Called under the scanner lock. */
inline void attach_file(FileSink* sink) noexcept
{
    try {
        auto& s = detail::state();
        std::lock_guard<std::mutex> lock(s.mutex);
        s.file = sink;
    } catch (...) {
    }
}

/** Stops writing to @p sink if it is the current one; call before the sink is destroyed. */
inline void detach_file(FileSink* sink) noexcept
{
    try {
        auto& s = detail::state();
        std::lock_guard<std::mutex> lock(s.mutex);
        if (s.file == sink) s.file = nullptr;
    } catch (...) {
    }
}

/**
 * @brief std::ostream that reports each completed line through log().
 *
 * Lets code written against `std::ostream&` (the E1 and LockPosition
 * helpers) feed the logger unchanged. A partial line is held until its
 * newline or the destruction of the stream; std::flush does not split a line.
 */
class LogStream : public std::ostream {
public:
    LogStream(Level level, const char* component)
        : std::ostream(nullptr), buffer_(level, component)
    {
        rdbuf(&buffer_);
    }

    /** Reports the line being written at @p level instead of the stream's own level. */
    void next_line_level(Level level) noexcept { buffer_.override_level(level); }

private:
    class Buffer : public std::streambuf {
    public:
        Buffer(Level level, const char* component) : level_(level), component_(component) {}
        ~Buffer() override { emit(); }
        void override_level(Level level) noexcept { override_ = true; override_level_ = level; }

    protected:
        int_type overflow(int_type ch) override
        {
            if (traits_type::eq_int_type(ch, traits_type::eof())) return traits_type::not_eof(ch);
            if (ch == '\n') emit();
            else line_.push_back(static_cast<char>(ch));
            return ch;
        }

    private:
        void emit() noexcept
        {
            if (!line_.empty()) log(override_ ? override_level_ : level_, component_, line_);
            line_.clear();
            override_ = false;
        }

        Level level_;
        const char* component_;
        std::string line_;
        bool override_ = false;
        Level override_level_ = Level::Info;
    } buffer_;
};

/** Stream manipulator: the current line is reported as an error (no-op on other streams). */
inline std::ostream& as_error(std::ostream& out)
{
    if (auto* stream = dynamic_cast<LogStream*>(&out)) stream->next_line_level(Level::Error);
    return out;
}

/** Stream manipulator: the current line is reported as information (no-op on other streams). */
inline std::ostream& as_info(std::ostream& out)
{
    if (auto* stream = dynamic_cast<LogStream*>(&out)) stream->next_line_level(Level::Info);
    return out;
}

/** Stream manipulator: the current line is reported as a warning (no-op on other streams). */
inline std::ostream& as_warning(std::ostream& out)
{
    if (auto* stream = dynamic_cast<LogStream*>(&out)) stream->next_line_level(Level::Warning);
    return out;
}

} // namespace logging
} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_LOG_H
