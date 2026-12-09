// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Offline checks of the exception description and its per-thread latch.
 *
 * Covers: a standard exception with its message and type, the catch site
 * (last path component only), an exception that is not a std::exception,
 * nested exceptions and their depth limit, the size limit with its explicit
 * marker, control characters, a call outside any handler, the report of the
 * latch (once, with its context, in the persistent sink as well), the
 * thread confinement of the latch, and the behaviour while every allocation
 * fails (the description and the log line must still be produced).
 */
#include "opticbook4800_exception_report.h"

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <algorithm>
#include <cstring>
#include <exception>
#include <functional>
#include <iostream>
#include <new>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace dg = opticbook4800::diagnostics;
namespace lg = opticbook4800::logging;

namespace {

// While armed, every operator new fails. malloc is untouched, which is what
// the C++ runtime uses to rethrow an existing exception.
std::atomic<bool> g_fail_allocations{false};

void check(bool ok, const std::string& message)
{
    if (!ok) throw std::runtime_error(message);
}

bool has(const char* text, const char* part)
{
    return std::string(text).find(part) != std::string::npos;
}

struct CustomThrowable {};

/** Collects the lines the logger sends to the persistent destination. */
class Sink : public lg::FileSink {
public:
    void append(const std::string& line) noexcept override
    {
        try { lines.push_back(line); } catch (...) {}
    }
    std::vector<std::string> lines;
};

dg::ExceptionText describe(const std::function<void()>& thrower, int line = 7)
{
    dg::ExceptionText text;
    try {
        thrower();
    } catch (...) {
        text.capture_current("/abs/build/dir/some_file.cpp", line, "some_method");
    }
    return text;
}

void nest(unsigned levels)
{
    if (levels == 0) throw std::runtime_error("level 0");
    try {
        nest(levels - 1);
    } catch (...) {
        std::throw_with_nested(std::runtime_error("level " + std::to_string(levels)));
    }
}

void standard_exception()
{
    const dg::ExceptionText t = describe([] { throw std::runtime_error("Missing E1 register"); });
    check(has(t.c_str(), "Exception std::runtime_error: Missing E1 register"), t.c_str());
    check(has(t.c_str(), "; caught at some_file.cpp:7 (some_method)"), t.c_str());
    check(!has(t.c_str(), "/abs/build"), "an absolute build path reached the text");
    check(!t.truncated(), "short text reported as truncated");

    const dg::ExceptionText logic = describe([] { throw std::logic_error("unreachable state"); });
    check(has(logic.c_str(), "Exception std::logic_error: unreachable state"), logic.c_str());

    dg::ExceptionText context = describe([] { throw std::runtime_error("x"); });
    context.add_context("phase", "MAIN_SCAN");
    context.add_context("session", "MAIN_SCAN_SENT");
    context.add_context("ignored", "");
    context.add_context("ignored", nullptr);
    check(has(context.c_str(), "(some_method); phase MAIN_SCAN; session MAIN_SCAN_SENT"),
          context.c_str());
    check(!has(context.c_str(), "ignored"), "an empty context field was written");
}

void unusual_exceptions()
{
    const dg::ExceptionText number = describe([] { throw 42; });
    check(has(number.c_str(), "Exception int (not derived from std::exception); caught at"),
          number.c_str());
    const dg::ExceptionText custom = describe([] { throw CustomThrowable(); });
    check(has(custom.c_str(), "CustomThrowable (not derived from std::exception)"), custom.c_str());
    const dg::ExceptionText memory = describe([] { throw std::bad_alloc(); });
    check(has(memory.c_str(), "Exception std::bad_alloc: std::bad_alloc"), memory.c_str());

    // Outside any handler nothing may terminate the process.
    dg::ExceptionText none;
    none.capture_current("x.cpp", 1, "f");
    check(has(none.c_str(), "(none active)"), none.c_str());
}

void nested_exceptions()
{
    const dg::ExceptionText two = describe([] { nest(1); });
    check(has(two.c_str(), "level 1; caused by"), two.c_str());
    check(has(two.c_str(), "std::runtime_error: level 0"), two.c_str());
    check(!has(two.c_str(), "caused by ..."), "a two-level chain was elided");

    const dg::ExceptionText deep = describe([] { nest(8); });
    unsigned causes = 0;
    for (const char* p = deep.c_str(); (p = std::strstr(p, "caused by")) != nullptr; ++p) ++causes;
    check(causes == dg::kMaxExceptionDepth, "a deep chain must stop at the depth limit: " +
                                            std::string(deep.c_str()));
    check(has(deep.c_str(), "caused by ..."), "an elided chain must say so");
    check(!has(deep.c_str(), "level 0"), "the depth limit was not applied");
}

void size_limit()
{
    const std::string huge(5000, 'x');
    const dg::ExceptionText t = describe([&] { throw std::runtime_error(huge); });
    check(std::strlen(t.c_str()) < dg::kExceptionTextBytes, "text exceeds its buffer");
    check(t.truncated(), "an over-long message must be reported as truncated");
    check(has(t.c_str(), "...[truncated]; caught at some_file.cpp:7 (some_method)"),
          "the marker and the catch site must survive truncation");

    // The context still fits after a truncated body.
    dg::ExceptionText with_context = t;
    with_context.add_context("phase", "READ_IMAGE");
    check(has(with_context.c_str(), "; phase READ_IMAGE"), "context lost after truncation");

    // A message just under the limit is kept whole.
    const std::string fits(300, 'y');
    const dg::ExceptionText ok = describe([&] { throw std::runtime_error(fits); });
    check(!ok.truncated() && has(ok.c_str(), fits.c_str()), "a 300-byte message was cut");

    // Control characters never split the record.
    const dg::ExceptionText lines = describe([] { throw std::runtime_error("a\nb\r\tc"); });
    check(has(lines.c_str(), "a b  c") && !has(lines.c_str(), "\n"), "line break kept");
}

void latch_and_report()
{
    Sink sink;
    lg::attach_file(&sink);
    dg::clear_recorded_exception();
    check(!dg::report_recorded_exception("PHASE", "EVENT"), "reported with nothing recorded");

    // The first exception wins; the call returns false for `return note(...)`.
    try { throw std::runtime_error("first cause"); }
    catch (...) { check(!dg::note_unexpected("usb", OPTICBOOK4800_SITE), "note must return false"); }
    try { throw std::runtime_error("second cause"); }
    catch (...) { dg::note_unexpected("scan", OPTICBOOK4800_SITE); }
    check(has(dg::recorded_exception_text(), "first cause") &&
          !has(dg::recorded_exception_text(), "second cause"), "the first exception must win");

    // Another thread has its own, empty latch.
    std::thread other([] {
        check(std::strlen(dg::recorded_exception_text()) == 0, "the latch leaked to another thread");
    });
    other.join();

    check(dg::report_recorded_exception("MAIN_SCAN", "MAIN_SCAN_SENT"), "nothing was reported");
    check(!dg::report_recorded_exception("MAIN_SCAN", "MAIN_SCAN_SENT"),
          "the same exception was reported twice");
    check(std::strlen(dg::recorded_exception_text()) == 0, "the latch was not cleared");
    check(sink.lines.size() == 1, "expected exactly one persistent line");
    const std::string& line = sink.lines[0];
    check(line.find(" ERROR usb: Exception std::runtime_error: first cause; caught at "
                    "exception_report_harness.cpp:") != std::string::npos, line);
    check(line.find("; phase MAIN_SCAN; session MAIN_SCAN_SENT\n") != std::string::npos, line);
    check(std::count(line.begin(), line.end(), '\n') == 1, "one record must be one line");
    lg::detach_file(&sink);
}

/** A std::runtime_error is the project's refusal channel: never latched; anything else is. */
void refusal_versus_unexpected()
{
    dg::clear_recorded_exception();
    try { throw std::runtime_error("guard refusal"); }
    catch (...) { check(dg::note_unless_refusal("usb", OPTICBOOK4800_SITE), "runtime_error is a refusal"); }
    check(std::strlen(dg::recorded_exception_text()) == 0, "a refusal was recorded");
    try { throw std::invalid_argument("bad argument"); }
    catch (...) { check(!dg::note_unless_refusal("usb", OPTICBOOK4800_SITE), "invalid_argument is unexpected"); }
    check(has(dg::recorded_exception_text(), "std::invalid_argument: bad argument"), "not recorded");
    dg::clear_recorded_exception();
    try { throw 3; }
    catch (...) { check(!dg::note_unless_refusal("usb", OPTICBOOK4800_SITE), "int is unexpected"); }
    check(has(dg::recorded_exception_text(), "not derived from std::exception"), "int not recorded");
    // A refusal never displaces an earlier unexpected exception, and vice versa the first one wins.
    try { throw std::runtime_error("later refusal"); }
    catch (...) { dg::note_unless_refusal("usb", OPTICBOOK4800_SITE); }
    check(!has(dg::recorded_exception_text(), "later refusal"), "a refusal replaced the cause");
    dg::clear_recorded_exception();
}

void allocation_failure(const char* stderr_capture)
{
    // The exception object exists before the allocator is disarmed.
    const std::exception_ptr pending = std::make_exception_ptr(std::runtime_error("out of room"));
    if (!std::freopen(stderr_capture, "w", stderr)) std::abort();
    dg::clear_recorded_exception();
    dg::ExceptionText text;
    g_fail_allocations = true;
    try {
        std::rethrow_exception(pending);
    } catch (...) {
        text.capture_current(OPTICBOOK4800_SITE);
        dg::note_unexpected("usb", OPTICBOOK4800_SITE);
    }

    // A long line cannot be built as a std::string: the fallback must speak.
    lg::log_text(lg::Level::Error, "sane", text.c_str(), "sane_start: internal error: ");
    lg::log_text(lg::Level::Info, "sane", text.c_str(), "dropped: ");
    const bool reported = dg::report_recorded_exception("PHASE", "EVENT");
    g_fail_allocations = false;
    std::fflush(stderr);

    check(has(text.c_str(), "Exception std::runtime_error: out of room"), text.c_str());
    check(reported, "the latch could not report while allocations failed");

    std::FILE* file = std::fopen(stderr_capture, "r");
    check(file != nullptr, "cannot read the stderr capture");
    std::string captured;
    char buffer[512];
    while (std::fgets(buffer, sizeof buffer, file)) captured += buffer;
    std::fclose(file);
    check(captured.find("opticbook4800: ERROR sane: sane_start: internal error: Exception "
                        "std::runtime_error: out of room") != std::string::npos, captured);
    check(captured.find("ERROR usb: Exception std::runtime_error: out of room") != std::string::npos,
          captured);
    check(captured.find("dropped") == std::string::npos, "a non-error line was written");
}

} // namespace

void* operator new(std::size_t size)
{
    if (g_fail_allocations.load()) throw std::bad_alloc();
    if (void* p = std::malloc(size ? size : 1)) return p;
    throw std::bad_alloc();
}

void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }

int main(int argc, char** argv)
{
    if (argc != 2) {
        std::fprintf(stderr, "usage: exception_report_harness STDERR_CAPTURE\n");
        return 2;
    }

    try {
        standard_exception();
        unusual_exceptions();
        nested_exceptions();
        size_limit();
        latch_and_report();
        refusal_versus_unexpected();
        allocation_failure(argv[1]);
    } catch (const std::exception& error) {
        std::fprintf(stdout, "EXCEPTION_REPORT_FAILED: %s\n", error.what());
        return 1;
    }

    std::printf("EXCEPTION_REPORT_OK\n");
    return 0;
}
