// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Offline handle lifecycle, allocation-failure and cancel/close race checks.
 *
 * Linked only with the simulation build and failing libusb stubs: no scanner
 * can be opened. Run under ASan/LSan and TSan by the test suite; the program
 * itself checks statuses, journal records and recovery after each fault.
 *
 *  - every allocation of sane_open() fails in turn: NO_MEM, no handle, and
 *    the next open succeeds (LeakSanitizer reports anything left behind);
 *  - the raw-frame reservation fails: the read reports NO_MEM before any
 *    journal record or USB request, and the next scan completes;
 *  - one thread calls sane_cancel() continuously with the current, a stale
 *    or a foreign handle while the main thread opens, scans and closes.
 */
#include <sane/sane.h>
#include "scanner_log_events.h"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <new>
#include <stdexcept>
#include <string>
#include <thread>

extern "C" {
SANE_Status sane_opticbook4800_init(SANE_Int*, SANE_Auth_Callback);
void sane_opticbook4800_exit();
SANE_Status sane_opticbook4800_open(SANE_String_Const, SANE_Handle*);
SANE_Status sane_opticbook4800_start(SANE_Handle);
const SANE_Option_Descriptor* sane_opticbook4800_get_option_descriptor(SANE_Handle, SANE_Int);
SANE_Status sane_opticbook4800_read(SANE_Handle, SANE_Byte*, SANE_Int, SANE_Int*);
SANE_Status sane_opticbook4800_control_option(SANE_Handle, SANE_Int, SANE_Action, void*,
                                              SANE_Int*);
void sane_opticbook4800_cancel(SANE_Handle);
void sane_opticbook4800_close(SANE_Handle);
}

namespace {

// Allocation fault injection. Both limits are disarmed by default; malloc
// keeps the sanitizers' allocation tracking.
std::atomic<long> g_countdown{-1};                 ///< Fails the Nth allocation from now.
std::atomic<std::size_t> g_fail_from_bytes{std::numeric_limits<std::size_t>::max()};

void* allocate(std::size_t size)
{
    if (size >= g_fail_from_bytes.load()) throw std::bad_alloc();
    long left = g_countdown.load();
    while (left > 0 && !g_countdown.compare_exchange_weak(left, left - 1)) {}
    if (left == 1) throw std::bad_alloc();
    if (void* p = std::malloc(size ? size : 1)) return p;
    throw std::bad_alloc();
}

void check(bool ok, const std::string& message)
{
    if (!ok) throw std::runtime_error(message);
}


/** Reads one frame to EOF; returns its status and byte count. */
SANE_Status read_frame(SANE_Handle handle, std::size_t& bytes)
{
    static SANE_Byte buffer[65536];
    SANE_Int got = 0;
    SANE_Status status;
    bytes = 0;
    while ((status = sane_opticbook4800_read(handle, buffer, sizeof buffer, &got)) ==
           SANE_STATUS_GOOD) bytes += static_cast<std::size_t>(got);
    return status;
}

void set_resolution(SANE_Handle handle, SANE_Int dpi)
{
    // Option 4 is the resolution (opticbook4800_sane_device.h, Option enum).
    check(sane_opticbook4800_control_option(handle, 4, SANE_ACTION_SET_VALUE, &dpi, nullptr) ==
          SANE_STATUS_GOOD, "set resolution");
}

void open_allocation_failures()
{
    // Every allocation of sane_open() fails once, in order, until an open
    // needs no more allocations than the countdown allows.
    for (long n = 1;; ++n) {
        SANE_Handle handle = nullptr;
        g_countdown.store(n);
        const SANE_Status status = sane_opticbook4800_open("opticbook4800", &handle);
        const bool injected = g_countdown.exchange(-1) == 0;
        if (status == SANE_STATUS_GOOD) {
            check(!injected, "open succeeded although an allocation failed");
            sane_opticbook4800_close(handle);
            check(n > 1, "open allocated nothing");
            return;
        }
        check(injected && status == SANE_STATUS_NO_MEM,
              "failed open did not report NO_MEM (allocation " + std::to_string(n) + ")");
        SANE_Handle retry = nullptr;
        check(sane_opticbook4800_open("opticbook4800", &retry) == SANE_STATUS_GOOD,
              "open after an allocation failure");
        sane_opticbook4800_close(retry);
    }
}

void frame_reservation_failure(const std::string& log)
{
    SANE_Handle handle = nullptr;
    check(sane_opticbook4800_open("opticbook4800", &handle) == SANE_STATUS_GOOD, "open");
    set_resolution(handle, 100);
    const unsigned begun = scanner_log::count_event(log, "BEGIN_SCAN");
    // The 100-dpi RGB raw frame is 8,983,650 bytes; nothing else is that large.
    g_fail_from_bytes.store(4u << 20);
    check(sane_opticbook4800_start(handle) == SANE_STATUS_GOOD, "start");
    std::size_t bytes = 0;
    const SANE_Status status = read_frame(handle, bytes);
    g_fail_from_bytes.store(std::numeric_limits<std::size_t>::max());
    check(status == SANE_STATUS_NO_MEM && bytes == 0, "frame reservation failure not NO_MEM");
    check(scanner_log::count_event(log, "BEGIN_SCAN") == begun, "USB session began without a frame buffer");
    // Wait for the worker to release the scanner, then scan normally.
    SANE_Status started;
    while ((started = sane_opticbook4800_start(handle)) == SANE_STATUS_DEVICE_BUSY)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    check(started == SANE_STATUS_GOOD, "start after a reservation failure");
    check(read_frame(handle, bytes) == SANE_STATUS_EOF && bytes == 850u * 1170 * 3,
          "scan after a reservation failure");
    sane_opticbook4800_close(handle);
}

void adaptive_reservation_failure(const std::string& log)
{
    SANE_Handle handle = nullptr;
    check(sane_opticbook4800_open("opticbook4800", &handle) == SANE_STATUS_GOOD, "open adaptive");
    SANE_Int mode = -1, adaptive = -1;
    for (SANE_Int i = 1; const auto* d = sane_opticbook4800_get_option_descriptor(handle, i); ++i) {
        if (d->name && std::strcmp(d->name, "mode") == 0) mode = i;
        if (d->name && std::strcmp(d->name, "adaptive-threshold") == 0) adaptive = i;
    }
    char bw[] = "Lineart";
    SANE_Word enabled = SANE_TRUE;
    check(mode > 0 && adaptive > 0 &&
          sane_opticbook4800_control_option(handle, mode, SANE_ACTION_SET_VALUE, bw, nullptr) ==
              SANE_STATUS_GOOD &&
          sane_opticbook4800_control_option(handle, adaptive, SANE_ACTION_SET_VALUE, &enabled,
                                           nullptr) == SANE_STATUS_GOOD, "adaptive options");
    const unsigned begun = scanner_log::count_event(log, "BEGIN_SCAN");
    // At 300 dpi the ring alone occupies 89,250 bytes. Fail synchronously,
    // before Device::start claims the journal/USB or starts its worker.
    g_fail_from_bytes.store(65536);
    const auto status = sane_opticbook4800_start(handle);
    g_fail_from_bytes.store(std::numeric_limits<std::size_t>::max());
    check(status == SANE_STATUS_NO_MEM &&
          scanner_log::count_event(log, "BEGIN_SCAN") == begun, "adaptive pre-admission NO_MEM");
    set_resolution(handle, 100);
    std::size_t bytes = 0;
    check(sane_opticbook4800_start(handle) == SANE_STATUS_GOOD &&
          read_frame(handle, bytes) == SANE_STATUS_EOF &&
          bytes == ((850u+7)/8)*1170, "adaptive retry after NO_MEM");
    sane_opticbook4800_close(handle);
}

void cancel_close_race(const std::string& log)
{
    std::atomic<const void*> target{nullptr};
    std::atomic<bool> stop{false};
    int foreign = 0;
    std::thread hammer([&] {
        while (!stop.load()) {
            sane_opticbook4800_cancel(const_cast<void*>(target.load()));
            sane_opticbook4800_cancel(&foreign);
        }
    });
    try {
        for (int cycle = 0; cycle < 50; ++cycle) {
            SANE_Handle handle = nullptr;
            check(sane_opticbook4800_open("opticbook4800", &handle) == SANE_STATUS_GOOD,
                  "open in race");
            target.store(handle);
            if (cycle % 10 == 0) {
                set_resolution(handle, 100);
                // The hammer may cancel this request at any boundary.
                const SANE_Status status = sane_opticbook4800_start(handle);
                check(status == SANE_STATUS_GOOD || status == SANE_STATUS_CANCELLED,
                      "start in race");
            }
            // Close waits for HOME; the handle stays a target until after it.
            sane_opticbook4800_close(handle);
        }
    } catch (...) {
        stop.store(true);
        hammer.join();
        throw;
    }
    stop.store(true);
    hammer.join();
    check(scanner_log::count_event(log, "UNCERTAIN") == 0, "a cancelled request did not rest");
}

} // namespace

void* operator new(std::size_t size) { return allocate(size); }
void* operator new[](std::size_t size) { return allocate(size); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

int main(int argc, char** argv)
{
    try {
        check(argc == 2, "Expected temporary state directory");
        check(setenv("OPTICBOOK4800_SIM_STATE_DIR", argv[1], 1) == 0, "simulation environment");
        const std::string log = std::string(argv[1]) + "/scanner.log";
        check(sane_opticbook4800_init(nullptr, nullptr) == SANE_STATUS_GOOD, "init");
        open_allocation_failures();
        frame_reservation_failure(log);
        adaptive_reservation_failure(log);
        cancel_close_race(log);
        sane_opticbook4800_exit();
        // A second init/exit cycle reopens the process-wide channel.
        check(sane_opticbook4800_init(nullptr, nullptr) == SANE_STATUS_GOOD, "reinit");
        SANE_Handle handle = nullptr;
        check(sane_opticbook4800_open("opticbook4800", &handle) == SANE_STATUS_GOOD, "reopen");
        sane_opticbook4800_close(handle);
        sane_opticbook4800_cancel(handle);
        sane_opticbook4800_exit();
        std::cout << "LIFECYCLE_FRONTEND_OK\n";
        return 0;
    } catch (const std::exception& error) {
        g_countdown.store(-1);
        g_fail_from_bytes.store(std::numeric_limits<std::size_t>::max());
        sane_opticbook4800_exit();
        std::cerr << error.what() << "\n";
        return 1;
    }
}
