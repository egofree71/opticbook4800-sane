// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_EXCEPTION_REPORT_H
#define BACKEND_OPTICBOOK4800_EXCEPTION_REPORT_H

/**
 * @file
 * @brief Description of the exception being handled, safe inside a handler.
 *
 * Two small facilities, both header-only and free of any dependency beyond
 * the C++11 library and, on GCC/Clang, <cxxabi.h>:
 *
 *  - ExceptionText turns "the exception being handled" into one line of text
 *    in a fixed buffer: its dynamic type, the original what() message, the
 *    chain of nested exceptions (bounded) and the place where it was CAUGHT.
 *    Nothing is allocated and nothing can throw, so a handler may call it
 *    while the process is out of memory.
 *  - A per-thread latch keeps the first unexpected exception that a component
 *    turned into a refusal (`false`, a failed status). The component records
 *    it where it is caught, in a few bytes of memory; the acquisition reports
 *    it once, with the phase and the last session event, while the persistent
 *    log is still attached.
 *
 * The file, line and function are the catch site (the interception point),
 * NOT the throw site: a handler cannot know where the exception originated.
 * The exception type and its what() message identify the throw in practice.
 *
 * What is an "unexpected" exception: an allocation failure, a logic error or
 * anything else that no code path was written to expect. A refusal by a
 * safety guard, a USB error code and a cancellation are ordinary return
 * values and never reach this module. The E1 and LockPosition helpers
 * deliberately use exceptions to report their refusals; the handlers that
 * convert those keep their own messages and do not use the latch.
 *
 * This module never touches the scanner and cannot change a USB request,
 * its order, a pause or a safety decision.
 */

#include "opticbook4800_log.h"

#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <new>
#include <stdexcept>
#include <string>
#include <typeinfo>

#if defined(__GNUC__) || defined(__clang__)
#include <cxxabi.h>
#endif

/** Arguments naming the place where an exception is caught: file, line, function. */
#define OPTICBOOK4800_SITE __FILE__, __LINE__, __func__

namespace opticbook4800 {
namespace diagnostics {

/** Capacity of an ExceptionText, terminating NUL included. */
constexpr std::size_t kExceptionTextBytes = 512;

/** Nested exceptions described, the outermost included; deeper causes are elided. */
constexpr unsigned kMaxExceptionDepth = 4;

/**
 * Refusal reason of a component whose failure was an unexpected exception.
 * It tells that case from a guard refusal and from a USB error; the exception
 * itself is in the failure report. Compare by content (std::strcmp): a
 * constant with internal linkage has a different address in each unit.
 */
constexpr const char* kUnexpectedExceptionReason = "unexpected exception (see the exception report)";

/**
 * @brief One line describing an exception, built in a fixed buffer.
 *
 * Layout: `Exception <type>: <what>[; caused by <type>: <what>...]; caught at
 * <file>:<line> (<function>)`, then the optional `; <label> <value>` context
 * fields. The body (types and messages) is limited to leave room for the
 * catch site and the context: an over-long body ends with `...[truncated]`.
 * Control characters, line breaks included, are replaced by spaces so that
 * one exception is always one log record.
 */
class ExceptionText {
public:
    constexpr ExceptionText() noexcept : text_{}, used_(0), body_cut_(false) {}

    /** Forgets the text. */
    void clear() noexcept
    {
        text_[0] = '\0';
        used_ = 0;
        body_cut_ = false;
    }

    bool empty() const noexcept { return used_ == 0; }
    const char* c_str() const noexcept { return text_; }
    /** True when a type or message did not fit and the body was cut. */
    bool truncated() const noexcept { return body_cut_; }

    /**
     * Replaces the text with the description of the exception being handled.
     * Call only from a catch handler; without an active exception it records
     * that fact instead of terminating. Never throws, never allocates (the
     * demangler may, and then the mangled name is used).
     * @param file The catch site's source file; only its last path component is kept.
     */
    void capture_current(const char* file, int line, const char* function) noexcept
    {
        clear();
        put("Exception ", kBodyLimit);
        if (!std::current_exception()) {
            put("(none active)", kBodyLimit);
        } else {
            describe_active(0);
        }
        if (body_cut_) mark_truncated();

        const char* slash = file ? std::strrchr(file, '/') : nullptr;
        const char* name = slash ? slash + 1 : (file ? file : "?");
        char site[32];
        std::snprintf(site, sizeof site, ":%d (", line);
        put("; caught at ", kExceptionTextBytes);
        put(name, kExceptionTextBytes);
        put(site, kExceptionTextBytes);
        put(function ? function : "?", kExceptionTextBytes);
        put(")", kExceptionTextBytes);
    }

    /** Appends `; <label> <value>` (for example the phase or the session event). */
    void add_context(const char* label, const char* value) noexcept
    {
        if (!value || !*value) return;
        put("; ", kExceptionTextBytes);
        put(label, kExceptionTextBytes);
        put(" ", kExceptionTextBytes);
        put(value, kExceptionTextBytes);
    }

private:
    static constexpr std::size_t kBodyLimit = 400;

    /** Appends @p text, sanitized, while the text stays below @p limit bytes. */
    void put(const char* text, std::size_t limit) noexcept
    {
        for (; *text; ++text) {
            if (used_ + 1 >= limit) {
                if (limit == kBodyLimit) body_cut_ = true;
                break;
            }

            const unsigned char c = static_cast<unsigned char>(*text);
            text_[used_++] = (c < 0x20 || c == 0x7f) ? ' ' : *text;
        }

        text_[used_] = '\0';
    }

    /** Replaces the end of the body with the explicit truncation marker. */
    void mark_truncated() noexcept
    {
        static const char marker[] = "...[truncated]";
        const std::size_t at = used_ + sizeof marker > kBodyLimit ? kBodyLimit - sizeof marker : used_;
        std::memcpy(text_ + at, marker, sizeof marker);
        used_ = at + sizeof marker - 1;
    }

    void put_type(const std::type_info& type) noexcept
    {
#if defined(__GNUC__) || defined(__clang__)
        int status = 0;
        char* demangled = abi::__cxa_demangle(type.name(), nullptr, nullptr, &status);
        if (demangled && status == 0) {
            put(demangled, kBodyLimit);
            std::free(demangled);
            return;
        }

        std::free(demangled);
#endif
        put(type.name(), kBodyLimit);
    }

    /** Describes the exception being handled; recurses into nested ones. */
    void describe_active(unsigned depth) noexcept
    {
        try {
            throw;
        } catch (const std::exception& error) {
            put_type(typeid(error));
            put(": ", kBodyLimit);
            put(error.what(), kBodyLimit);
            const std::nested_exception* nested = dynamic_cast<const std::nested_exception*>(&error);
            if (nested && nested->nested_ptr()) {
                if (depth + 1 >= kMaxExceptionDepth) {
                    put("; caused by ...", kBodyLimit);
                } else {
                    put("; caused by ", kBodyLimit);
                    try {
                        nested->rethrow_nested();
                    } catch (...) {
                        describe_active(depth + 1);
                    }
                }
            }
        } catch (...) {
#if defined(__GNUC__) || defined(__clang__)
            const std::type_info* type = abi::__cxa_current_exception_type();
            if (type) put_type(*type);
            else put("unknown type", kBodyLimit);
#else
            put("unknown type", kBodyLimit);
#endif
            put(" (not derived from std::exception)", kBodyLimit);
        }
    }

    char text_[kExceptionTextBytes];
    std::size_t used_;
    bool body_cut_;
};

/**
 * @brief The first unexpected exception a component turned into a refusal.
 *
 * Kept per thread: the whole acquisition runs in one worker thread, and so
 * do its handlers and its report. First one wins, because later failures are
 * usually consequences of it.
 */
struct RecordedException {
    ExceptionText text;
    const char* component = nullptr;   ///< Logger component, a string literal; null when empty.
};

inline RecordedException& recorded_exception() noexcept
{
    static thread_local RecordedException record;
    return record;
}

/** Forgets the recorded exception; the start of every acquisition does this. */
inline void clear_recorded_exception() noexcept
{
    RecordedException& record = recorded_exception();
    record.text.clear();
    record.component = nullptr;
}

/**
 * Records the exception being handled unless one is already held.
 * @param component Logger component the report will use; a string literal.
 * @return Always false, so that a handler can `return note_unexpected(...)`
 *         where the failed operation returns bool.
 */
inline bool note_unexpected(const char* component, const char* file, int line,
                            const char* function) noexcept
{
    RecordedException& record = recorded_exception();
    if (record.component == nullptr) {
        record.text.capture_current(file, line, function);
        record.component = component;
    }

    return false;
}

/**
 * Like note_unexpected(), but a std::runtime_error (the project's channel for
 * refusals and USB failures, whose message is the cause) is left alone.
 * For handlers that catch every exception but must still keep the type of a
 * software fault. Call it only from inside a catch block.
 * @return true for a std::runtime_error (a refusal: nothing was recorded),
 *         false for anything else (recorded as unexpected).
 */
inline bool note_unless_refusal(const char* component, const char* file, int line,
                                const char* function) noexcept
{
    try {
        throw;
    } catch (const std::runtime_error&) {
        return true;
    } catch (...) {
        note_unexpected(component, file, line, function);
        return false;
    }
}

/**
 * Assigns @p text to @p target from inside an error handler. An allocation
 * failure leaves the target empty instead of throwing out of the handler.
 */
inline void assign_text(std::string& target, const char* text) noexcept
{
    try {
        target = text;
    } catch (...) {
        target.clear();
    }
}

/** The recorded description, empty when none is held. For tests and diagnostics. */
inline const char* recorded_exception_text() noexcept
{
    return recorded_exception().text.c_str();
}

/**
 * Logs the recorded exception once at ERROR, with its context, then forgets it.
 *
 * Call while the persistent log is still attached. Idempotent: a second call
 * finds nothing to report, so an exception is never logged at two levels.
 * @param phase Pipeline phase name, or null.
 * @param session Last session event name, or null.
 * @return True when a line was written.
 */
inline bool report_recorded_exception(const char* phase, const char* session) noexcept
{
    RecordedException& record = recorded_exception();
    if (record.component == nullptr) return false;
    record.text.add_context("phase", phase);
    record.text.add_context("session", session);
    logging::log_text(logging::Level::Error, record.component, record.text.c_str());
    clear_recorded_exception();
    return true;
}

} // namespace diagnostics
} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_EXCEPTION_REPORT_H
