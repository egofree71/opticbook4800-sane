// SPDX-License-Identifier: GPL-2.0-or-later

// Exercises the production logger with a fixed message sequence.
//
// argv[1]: file that receives the records offered to the attached FileSink.
// The console verbosity comes from SANE_DEBUG_OPTICBOOK4800, which the logger
// reads once per process, so the Python test starts one process per setting.
// stdout carries a single marker line: logging must never write to stdout.
#include "../../sane/backend/opticbook4800/opticbook4800_log.h"

#include <cstdio>
#include <fstream>
#include <iostream>
#include <string>

namespace log = opticbook4800::logging;

namespace {
class FileCapture : public log::FileSink {
public:
    explicit FileCapture(const std::string& path) : path_(path) {}
    void append(const std::string& line) noexcept override
    {
        std::ofstream out(path_, std::ios::app);
        out << line;
    }

private:
    std::string path_;
};
}  // namespace

int main(int argc, char** argv)
{
    if (argc != 2) return 2;
    const std::string path = argv[1];
    FileCapture sink(path);
    FileCapture other(path + ".other");

    // Before a sink is attached nothing may reach the file.
    log::log(log::Level::Error, "test", "before-attach");

    log::attach_file(&sink);
    log::log(log::Level::Error, "test", "level-error");
    log::log(log::Level::Warning, "test", "level-warning");
    log::log(log::Level::Info, "test", "level-info");
    log::log(log::Level::Debug, "test", "level-debug");
    log::persist(log::Level::Info, "test", "file-only");
    log::log(log::Level::Info, "test", "first\n\nsecond\n");

    {
        log::LogStream stream(log::Level::Info, "stream");
        stream << "partial" << std::flush;           // flush must not split a line
        stream << " line\n";
        stream << log::as_error << "marked\n";       // overrides one line only
        stream << "after-marked\n";
        stream << log::as_warning << "warned\n";
        stream << "unterminated";                    // reported on destruction
    }

    // Detaching a sink that is not current changes nothing; detaching the
    // current one stops file output.
    log::detach_file(&other);
    log::log(log::Level::Info, "test", "still-attached");
    log::detach_file(&sink);
    log::log(log::Level::Error, "test", "after-detach");

    std::puts("LOG_HARNESS_OK");
    return 0;
}
