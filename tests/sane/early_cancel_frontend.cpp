// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Offline SANE worker cancellation through the exported entry points.
 *
 * Linked exclusively to the standard simulation build and failing libusb stubs.
 * Poll the diagnostic main-start record to cancel before the first image
 * block. No real scanner can be opened.
 */
#include <sane/sane.h>
#include "scanner_log_events.h"
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <sys/select.h>

extern "C" {
SANE_Status sane_opticbook4800_init(SANE_Int*, SANE_Auth_Callback);
void sane_opticbook4800_exit();
SANE_Status sane_opticbook4800_open(SANE_String_Const, SANE_Handle*);
SANE_Status sane_opticbook4800_start(SANE_Handle);
SANE_Status sane_opticbook4800_read(SANE_Handle, SANE_Byte*, SANE_Int, SANE_Int*);
SANE_Status sane_opticbook4800_get_select_fd(SANE_Handle, SANE_Int*);
void sane_opticbook4800_cancel(SANE_Handle);
void sane_opticbook4800_close(SANE_Handle);
}

namespace {
void check(bool ok, const char* message)
{
    if (!ok) throw std::runtime_error(message);
}


void wait_event(const std::string& path, const std::string& event, unsigned n)
{
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
    while (scanner_log::count_event(path, event) < n) {
        check(std::chrono::steady_clock::now() < deadline, "journal wait expired");
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}
}

int main(int argc, char** argv)
{
    try {
        check(argc == 2, "Expected temporary state directory");
        check(setenv("OPTICBOOK4800_SIM_STATE_DIR", argv[1], 1) == 0 &&
              setenv("OPTICBOOK4800_SIM_FIRST_MAIN_BULK_MS", "500", 1) == 0,
              "simulation environment");
        const std::string path = std::string(argv[1]) + "/scanner.log";
        SANE_Handle handle = nullptr;
        // A null or foreign handle is ignored, not dereferenced (async-signal path).
        int foreign = 0;
        sane_opticbook4800_cancel(nullptr);
        sane_opticbook4800_cancel(&foreign);
        check(sane_opticbook4800_init(nullptr, nullptr) == SANE_STATUS_GOOD &&
              sane_opticbook4800_open("opticbook4800", &handle) == SANE_STATUS_GOOD,
              "open simulation");
        check(sane_opticbook4800_start(handle) == SANE_STATUS_GOOD, "start");
        wait_event(path, "MAIN_SCAN_SENT", 1);
        SANE_Int fd = -1, got = -1;
        check(sane_opticbook4800_get_select_fd(handle, &fd) == SANE_STATUS_GOOD, "select fd");
        sane_opticbook4800_cancel(handle);
        sane_opticbook4800_cancel(handle);
        SANE_Byte buffer[65536];
        check(sane_opticbook4800_read(handle, buffer, sizeof buffer, &got) ==
              SANE_STATUS_CANCELLED && got == 0, "cancelled read");
        check(sane_opticbook4800_read(handle, buffer, sizeof buffer, &got) ==
              SANE_STATUS_CANCELLED && got == 0, "repeated cancelled read");
        fd_set set;
        FD_ZERO(&set);
        FD_SET(fd, &set);
        timeval tv{0, 0};
        check(select(fd + 1, &set, nullptr, nullptr, &tv) == 1, "cancel wakeup");
        // A generic frontend may restart immediately; the preceding
        // cancellation must stay asserted until the worker releases USB.
        SANE_Status status = sane_opticbook4800_start(handle);
        check(status == SANE_STATUS_GOOD, "immediate start after cancellation");
        check(scanner_log::count_event(path, "CANCEL_RESTED") == 1 &&
              scanner_log::count_event(path, "IMAGE_COMPLETE") == 0,
              "restart erased the previous cancellation");
        // The cancelled request reported its own durations and result before releasing.
        check(scanner_log::contains(path, "INFO scan: Cancellation completed in ") &&
              scanner_log::contains(path, "INFO scan: Result CANCELLED (") &&
              scanner_log::contains(path, "INFO scan: Duration: preparation ") &&
              scanner_log::contains(path, " (interrupted)") &&
              scanner_log::contains(path, "INFO scan: Image acquisition interrupted after "),
              "cancelled request summary missing from scanner.log");
        check(!scanner_log::contains(path, "return and finalization"),
              "cancelled request reported a return phase it did not run");
        std::size_t bytes = 0;
        while ((status = sane_opticbook4800_read(handle, buffer, sizeof buffer, &got)) ==
               SANE_STATUS_GOOD) bytes += static_cast<std::size_t>(got);
        check(status == SANE_STATUS_EOF && bytes == 2550u * 3510 * 3, "warm rescan pixels");
        sane_opticbook4800_cancel(handle);
        check(sane_opticbook4800_start(handle) == SANE_STATUS_GOOD, "start before close");
        wait_event(path, "MAIN_SCAN_SENT", 3);
        sane_opticbook4800_close(handle);
        check(scanner_log::count_event(path, "CANCEL_RESTED") == 2 &&
              scanner_log::count_event(path, "SCAN_RESTED") == 1 &&
              scanner_log::count_event(path, "UNCERTAIN") == 0, "close did not wait for HOME");
        // The closed handle is stale: sane_cancel() must ignore it.
        sane_opticbook4800_cancel(handle);
        sane_opticbook4800_cancel(&foreign);
        sane_opticbook4800_exit();
        std::cout << "EARLY_CANCEL_FRONTEND_OK\n";
        return 0;
    } catch (const std::exception& error) {
        sane_opticbook4800_exit();
        std::cerr << error.what() << "\n";
        return 1;
    }
}
