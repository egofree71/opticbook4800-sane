// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Exceptions at the SANE worker boundary, with fake acquirers.
 *
 * No USB, no simulator: the Device is driven with an Acquirer that throws
 * from prepare(), acquire() (before or after the image is published) or
 * release(). Checks that no exception escapes the worker thread (that would
 * be std::terminate), that the SANE status is the one the frontend always
 * got, that the claimed resources are released exactly once, and that the
 * exception report reaches the persistent log BEFORE release() detaches it
 * (the real release() drops the scanner lock and with it the journal).
 */
#include "../../sane/backend/opticbook4800/opticbook4800_log.h"
#include "../../sane/standalone/opticbook4800_sane_device.h"

#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <new>
#include <stdexcept>
#include <string>
#include <vector>

using namespace opticbook4800;
using namespace opticbook4800::saneapi;

namespace {

int failures = 0;
CancelChannel g_channel;

void check(bool ok, const std::string& what)
{
    if (!ok) {
        std::fprintf(stderr, "FAILED: %s\n", what.c_str());
        ++failures;
    }
}

/** Stands for the journal's log file: lines persisted while it is attached. */
class CaptureSink final : public logging::FileSink {
public:
    void append(const std::string& line) noexcept override
    {
        try {
            std::lock_guard<std::mutex> lock(mutex);
            lines.push_back(line);
        } catch (...) {
        }
    }
    std::vector<std::string> snapshot()
    {
        std::lock_guard<std::mutex> lock(mutex);
        return lines;
    }
    std::mutex mutex;
    std::vector<std::string> lines;
};

enum class Where { NONE, PREPARE, ACQUIRE, AFTER_PUBLISH, RELEASE };
enum class Kind { RUNTIME, LOGIC, NON_STD, BAD_ALLOC };

[[noreturn]] void raise(Kind kind)
{
    switch (kind) {
    case Kind::RUNTIME: throw std::runtime_error("scripted runtime failure");
    case Kind::LOGIC:   throw std::logic_error("scripted software fault");
    case Kind::NON_STD: throw 7;
    case Kind::BAD_ALLOC: throw std::bad_alloc();
    }
    throw 0;
}

struct Script {
    Where where = Where::NONE;
    Kind kind = Kind::LOGIC;
    CaptureSink sink;
    unsigned prepares = 0, acquisitions = 0, releases = 0;
    std::vector<std::string> persisted_at_release;   ///< What the sink held when release() ran.
};

class ThrowingAcquirer final : public Acquirer {
public:
    explicit ThrowingAcquirer(Script& script) : script_(script) {}
    PlatenGeometry geometry(std::uint32_t dpi) const override
    {
        return PlatenGeometry{40 * dpi / 300u, 30 * dpi / 300u, dpi};
    }
    std::int64_t minimum_selection_fixed() const override { return 0; }
    SANE_Status prepare(std::string&) override
    {
        ++script_.prepares;
        logging::attach_file(&script_.sink);        // the journal claimed by prepare()
        if (script_.where == Where::PREPARE) raise(script_.kind);
        return SANE_STATUS_GOOD;
    }
    SANE_Status acquire(ImageMode, std::uint32_t dpi, const PixelRect&, const FramePublisher& publish,
                        std::string&, const std::atomic<bool>&) override
    {
        ++script_.acquisitions;
        if (script_.where == Where::ACQUIRE) raise(script_.kind);
        const PlatenGeometry platen = geometry(dpi);
        std::vector<std::uint8_t> frame(platen.width_px * platen.height_px * 3u, 0x5a);
        const SANE_Status published = publish(std::make_shared<std::vector<std::uint8_t>>(std::move(frame)),
                                        PixelRect(0, 0, platen.width_px, platen.height_px), platen.height_px, true);
        if (script_.where == Where::AFTER_PUBLISH) raise(script_.kind);
        return published;
    }
    void release() override
    {
        ++script_.releases;
        script_.persisted_at_release = script_.sink.snapshot();
        logging::detach_file(&script_.sink);        // the lock, and the log, are gone
        if (script_.where == Where::RELEASE) raise(script_.kind);
    }
private:
    Script& script_;
};

const char* kind_name(Kind kind)
{
    switch (kind) {
    case Kind::RUNTIME: return "runtime_error";
    case Kind::LOGIC: return "logic_error";
    case Kind::NON_STD: return "non-std";
    case Kind::BAD_ALLOC: return "bad_alloc";
    }
    return "?";
}

/** The persisted line that reports the exception of @p kind, or empty. */
std::string exception_line(const std::vector<std::string>& lines, Kind kind)
{
    const char* needle = "Exception ";
    switch (kind) {
    case Kind::RUNTIME: needle = "Exception std::runtime_error: scripted runtime failure; "; break;
    case Kind::LOGIC: needle = "Exception std::logic_error: scripted software fault; "; break;
    case Kind::NON_STD: needle = "Exception int (not derived from std::exception); "; break;
    case Kind::BAD_ALLOC: needle = "Exception std::bad_alloc: "; break;
    }
    for (const auto& line : lines)
        if (line.find(" ERROR ") != std::string::npos && line.find(needle) != std::string::npos &&
            line.find("caught at opticbook4800_sane_device.cpp:") != std::string::npos)
            return line;
    return std::string();
}

unsigned count_matching(const std::vector<std::string>& lines, const char* needle)
{
    unsigned n = 0;
    for (const auto& line : lines)
        if (line.find(needle) != std::string::npos) ++n;
    return n;
}

SANE_Status read_to_end(Device& d, std::size_t& bytes)
{
    static SANE_Byte buffer[65536];
    SANE_Int got = 0;
    SANE_Status status;
    bytes = 0;
    while ((status = d.read(buffer, sizeof buffer, &got)) == SANE_STATUS_GOOD)
        bytes += static_cast<std::size_t>(got);
    return status;
}

SANE_Status expected_failure(Kind kind)
{
    return kind == Kind::BAD_ALLOC ? SANE_STATUS_NO_MEM : SANE_STATUS_IO_ERROR;
}

/** acquire() throws before any image: the frontend sees the status, once released. */
void test_acquire_throws(Kind kind)
{
    const std::string name = std::string("acquire throws ") + kind_name(kind);
    Script script;
    script.where = Where::ACQUIRE;
    script.kind = kind;
    {
        Device d(std::unique_ptr<Acquirer>(new ThrowingAcquirer(script)), g_channel);
        check(d.start() == SANE_STATUS_GOOD, name + ": start");
        std::size_t bytes = 0;
        SANE_Byte byte;
        SANE_Int got = 0;
        check(read_to_end(d, bytes) == expected_failure(kind) && bytes == 0, name + ": status");
        check(d.read(&byte, 1, &got) == expected_failure(kind), name + ": status persists");
        d.cancel();
    }
    check(script.releases == 1, name + ": released exactly once");
    // The report was persisted while the log was still attached.
    const std::string line = exception_line(script.persisted_at_release, kind);
    check(!line.empty(), name + ": exception persisted before release");
    check(line.find("acquisition failed: ") != std::string::npos, name + ": phase prefix");
    const std::size_t newline = line.find('\n');
    check(newline == line.size() - 1 && line.find('/') == std::string::npos,
          name + ": one line, no path");
    check(count_matching(script.persisted_at_release, "acquisition failed") == 1,
          name + ": one failure line, not repeated at two levels");
}

/** acquire() throws after publishing: the delivered frame stays valid. */
void test_throw_after_publication(Kind kind)
{
    const std::string name = std::string("throw after publication ") + kind_name(kind);
    Script script;
    script.where = Where::AFTER_PUBLISH;
    script.kind = kind;
    {
        Device d(std::unique_ptr<Acquirer>(new ThrowingAcquirer(script)), g_channel);
        check(d.start() == SANE_STATUS_GOOD, name + ": start");
        std::size_t bytes = 0;
        check(read_to_end(d, bytes) == SANE_STATUS_EOF && bytes == 40u * 30u * 3u,
              name + ": complete frame then EOF");
        d.cancel();
    }
    check(script.releases == 1, name + ": released exactly once");
    check(!exception_line(script.persisted_at_release, kind).empty(),
          name + ": exception persisted before release");
    check(count_matching(script.persisted_at_release, "see the Result line above") == 0,
          name + ": no misleading completion line");
}

/** release() itself throws: the worker survives and the frontend is told. */
void test_release_throws(Kind kind)
{
    const std::string name = std::string("release throws ") + kind_name(kind);
    Script script;
    script.where = Where::RELEASE;
    script.kind = kind;
    {
        Device d(std::unique_ptr<Acquirer>(new ThrowingAcquirer(script)), g_channel);
        check(d.start() == SANE_STATUS_GOOD, name + ": start");
        std::size_t bytes = 0;
        check(read_to_end(d, bytes) == SANE_STATUS_EOF && bytes == 40u * 30u * 3u,
              name + ": the delivered frame is not destroyed");
        d.cancel();
    }
    check(script.releases == 1, name + ": release attempted once");
}

/** prepare() throws inside sane_start(): resources handed back, handle reusable. */
void test_prepare_throws(Kind kind)
{
    const std::string name = std::string("prepare throws ") + kind_name(kind);
    Script script;
    script.where = Where::PREPARE;
    script.kind = kind;
    {
        Device d(std::unique_ptr<Acquirer>(new ThrowingAcquirer(script)), g_channel);
        SANE_Byte byte;
        SANE_Int got = 0;
        check(d.start() == expected_failure(kind), name + ": start status");
        check(script.acquisitions == 0, name + ": no acquisition");
        check(script.releases == 1, name + ": claimed resources released");
        check(!exception_line(script.persisted_at_release, kind).empty() ||
              kind == Kind::BAD_ALLOC,
              name + ": exception persisted before release");
        check(d.read(&byte, 1, &got) == SANE_STATUS_INVAL, name + ": no frame");
        // The handle is usable again once the fault is gone.
        script.where = Where::NONE;
        check(d.start() == SANE_STATUS_GOOD, name + ": next start");
        std::size_t bytes = 0;
        check(read_to_end(d, bytes) == SANE_STATUS_EOF && bytes == 40u * 30u * 3u,
              name + ": next scan completes");
        d.cancel();
    }
    check(script.releases == 2, name + ": second acquisition released");
}

} // namespace

int main()
{
    g_channel.open();
    const Kind kinds[] = {Kind::RUNTIME, Kind::LOGIC, Kind::NON_STD, Kind::BAD_ALLOC};
    for (const Kind kind : kinds) {
        test_acquire_throws(kind);
        test_throw_after_publication(kind);
        test_release_throws(kind);
        test_prepare_throws(kind);
    }
    if (failures) {
        std::fprintf(stderr, "%d failure(s)\n", failures);
        return 1;
    }
    std::puts("WORKER_EXCEPTION_OK");
    return 0;
}
