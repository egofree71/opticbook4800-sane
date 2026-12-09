// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/**
 * @file
 * @brief Standalone SANE backend `opticbook4800` (libsane-opticbook4800.so.1).
 *
 * Loaded by SANE's `dll` meta-backend (add `opticbook4800` to dll.conf or
 * dll.d). Scope: Plustek OpticBook 4800 (07b3:1301), integer 100..1200 dpi,
 * RGB or hardware gray, full or selected-rectangle acquisition by the
 * bounded hardware path, with global sampling phase preserved. See
 * docs/ARCHITECTURE.md.
 *
 * This translation unit holds only the C entry points and the choice of
 * acquirer. The handle logic is in opticbook4800_sane_device.{h,cpp}; the
 * material-first acquisition policy (admission, recovery, calibration reuse,
 * acquire_scan()) is in opticbook4800_material_acquirer.{h,cpp}.
 *
 * Frontend integration:
 *  - no terminal "[y/N]" question: pressing Scan/Preview in the frontend is
 *    the operator's action; the hardware build and the installation of the
 *    backend are the owner's explicit opt-in;
 *  - the frontend's signal handling is left untouched; sane_cancel() signals
 *    the worker, which interrupts the image transfer at a verified block
 *    boundary and confirms HOME before reuse. Close/exit wait;
 *  - status-returning entry points translate exceptions to SANE status
 *    (NO_MEM for allocation failure, IO_ERROR otherwise); close and exit
 *    cleanup use a diagnostic guard. Descriptor lookup and cancellation
 *    are direct nonthrowing paths.
 *
 * Builds:
 *  - hardware: OPTICBOOK4800_ENABLE_SANE_BACKEND_USB, with the complete
 *    standard runtime and HOME recovery; real libusb and panel endpoint 0x83;
 *  - simulation (tests only): OPTICBOOK4800_SANE_BACKEND_SIMULATION with
 *    the mock libusb header and the synthetic GL845
 *    (tests/sane/opticbook4800_sim_acquirer.h); no device can be opened.
 *
 * All four button sensors are available on every handle; only a sensor
 * query can read the endpoint. Acquisition and button polling share the lock.
 */

#if !defined(OPTICBOOK4800_SANE_BACKEND_SIMULATION) && \
    !defined(OPTICBOOK4800_ENABLE_SANE_BACKEND_USB)
#error "Select the hardware or simulation backend build explicitly"
#endif
#if defined(OPTICBOOK4800_SANE_BACKEND_SIMULATION) && defined(OPTICBOOK4800_ENABLE_SANE_BACKEND_USB)
#error "The simulation backend must never be built with the hardware gate"
#endif
#if !defined(OPTICBOOK4800_ENABLE_SCAN300_FULL_USB) || \
    !defined(OPTICBOOK4800_ENABLE_LOCK_POSITION_USB) || \
    !defined(OPTICBOOK4800_ENABLE_SUCCESSIVE_SCAN_USB)
#error "The SANE backend reuses the validated full-area, LockPosition and successive-scan paths: enable all three capabilities"
#endif

// Recovery is part of the standard backend.
#if !defined(OPTICBOOK4800_ENABLE_HOME_RECOVERY_USB)
#error "Standard SANE backend requires HOME recovery support"
#endif

// The standalone maintenance commands depend on this runtime, not vice versa.
#include "../backend/opticbook4800/opticbook4800_exception_report.h"
#include "../backend/opticbook4800/opticbook4800_scan_runtime.h"
#include "../backend/opticbook4800/opticbook4800_reference_io.h"

#include "opticbook4800_material_acquirer.h"
#include "opticbook4800_sane_device.h"

#if defined(OPTICBOOK4800_SANE_BACKEND_SIMULATION)
#include "../../tests/sane/opticbook4800_sim_acquirer.h"
#else
#include "opticbook4800_libusb_presence.h"
#include "opticbook4800_libusb_buttons.h"
#include <libusb-1.0/libusb.h>
#endif

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <new>
#include <thread>

#define OB4800_EXPORT extern "C" __attribute__((visibility("default")))

namespace {

using namespace opticbook4800;

#if !defined(OPTICBOOK4800_SANE_BACKEND_SIMULATION)
class HardwareAcquirer final : public MaterialAcquirer {
public:
    saneapi::ButtonEventSource* buttons() override { return &buttons_; }
private:
    const char* state_directory() override { return kStateDirectory; }
    void open_transport() override
    {
        // Software policy: a button poll of another process holds
        // interface 0 for one bounded read (kButtonReadTimeoutMs). Opening,
        // enumerating and claiming send no request to the device, so the
        // claim alone is attempted again, for at most one second, before the
        // start is refused. Every other failure is reported at once.
        constexpr int kClaimWaitSeconds = 1;
        constexpr int kClaimRetryMs = 50;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(kClaimWaitSeconds);
        for (;;) {
            try {
                usb_.reset(new LibusbTransactions());
                return;
            } catch (const ScannerClaimFailed&) {
                if (std::chrono::steady_clock::now() >= deadline) throw;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(kClaimRetryMs));
        }
    }
    void close_transport() override { usb_.reset(); }
    ScanUsbTransactions& transport() override { return *usb_; }
    LockPositionClock& clock() override { return clock_; }
    unsigned connection_id() const noexcept override { return usb_->connection_id(); }
    SANE_Status enumerated_connection(unsigned& connection) override
    { return presence_.enumerate(connection); }
    const char* usb_library_version() const noexcept override
    {
        static char text[32];
        const libusb_version* version = libusb_get_version();
        std::snprintf(text, sizeof text, "%u.%u.%u", static_cast<unsigned>(version->major),
                      static_cast<unsigned>(version->minor), static_cast<unsigned>(version->micro));
        return text;
    }
    std::unique_ptr<LibusbTransactions> usb_;
    SteadyLockClock clock_;
    LibusbButtonSource buttons_;
    LibusbPresence presence_;
};
using BackendAcquirer = HardwareAcquirer;

bool device_present()
{
    unsigned connection = 0;
    LibusbPresence presence;
    if (presence.enumerate(connection) != SANE_STATUS_GOOD)
        throw std::runtime_error("Scanner USB enumeration failed or ambiguous");
    return connection != 0;
}
const char* const kModel = "OpticBook 4800";
#else
using BackendAcquirer = simulation::SimulationAcquirer;
using simulation::device_present;
const char* const kModel = simulation::kModel;
#endif

// ---- SANE entry points ------------------------------------------------

std::mutex g_mutex;
std::unique_ptr<saneapi::Device> g_device;    // single scanner, single handle; under g_mutex
// sane_cancel() may run in a signal handler and cannot take g_mutex. It
// compares its argument with this lock-free copy of the open handle and then
// touches only g_cancel, a static object with a trivial destructor that
// outlives every Device. A cancellation racing sane_close() therefore never
// reaches the destroyed handle; at worst it leaves a request that the next
// sane_start() clears.
std::atomic<const void*> g_open_handle{nullptr};
static_assert(ATOMIC_POINTER_LOCK_FREE == 2, "sane_cancel requires a lock-free pointer");
saneapi::CancelChannel g_cancel;
SANE_Device g_sane_device{"opticbook4800", "Plustek", nullptr, "flatbed scanner"};
const SANE_Device* g_list_present[] = {&g_sane_device, nullptr};
const SANE_Device* g_list_empty[] = {nullptr};

/**
 * Reports the exception being handled at the C ABI: its type, its message and
 * the catch site, in one ERROR line. Called from a handler; never throws and
 * allocates nothing, so it also works when the exception is an allocation
 * failure.
 */
void report_exception(const char* entry, const char* file, int line,
                      const char* function) noexcept
{
    diagnostics::ExceptionText text;
    text.capture_current(file, line, function);
    char prefix[64];
    std::snprintf(prefix, sizeof prefix, "%s: internal error: ", entry);
    logging::log_text(logging::Level::Error, "sane", text.c_str(), prefix);
}

/**
 * Runs an entry-point body that returns a SANE status. No C++ exception may
 * cross the C ABI: an allocation failure becomes NO_MEM, anything else
 * (including an exception that is not a std::exception) IO_ERROR.
 */
template <typename Body>
SANE_Status guarded(const char* entry, Body body) noexcept
{
    try {
        return body();
    } catch (const std::bad_alloc&) {
        report_exception(entry, OPTICBOOK4800_SITE);
        return SANE_STATUS_NO_MEM;
    } catch (...) {
        report_exception(entry, OPTICBOOK4800_SITE);
        return SANE_STATUS_IO_ERROR;
    }
}

/** Same barrier for entry points without a status. */
template <typename Body>
void guarded_void(const char* entry, Body body) noexcept
{
    try {
        body();
    } catch (...) {
        report_exception(entry, OPTICBOOK4800_SITE);
    }
}

/** Destroys the open handle, waiting for a running acquisition; caller holds g_mutex. */
void destroy_device_unlocked()
{
    g_open_handle.store(nullptr);
    g_device.reset();                        // waits for the validated return to HOME
}

void shutdown_backend() noexcept
{
    // A frontend exiting without sane_close() must not kill a running
    // acquisition: wait for the validated sequence to end at HOME.
    guarded_void("exit", [] {
        std::lock_guard<std::mutex> lock(g_mutex);
        destroy_device_unlocked();
        g_cancel.close();
    });
}

// Register cleanup after its dependencies have been initialized. This also
// runs on ordinary DSO unload, before the logger and snapshot stream die.
struct BackendLifetime {
    ~BackendLifetime() { shutdown_backend(); }
};

void initialize_lifetime()
{
    (void)logging::console_level();
    (void)reference_io::null_stream();
#if defined(OPTICBOOK4800_SANE_BACKEND_SIMULATION)
    (void)simulation::world_storage();
#endif
    static BackendLifetime lifetime;
    (void)lifetime;
}

saneapi::Device* device_of(SANE_Handle handle)
{
    return handle && handle == g_device.get() ? g_device.get() : nullptr;
}

} // namespace

OB4800_EXPORT SANE_Status sane_opticbook4800_init(SANE_Int* version_code, SANE_Auth_Callback)
{
    return guarded("sane_init", [&]() -> SANE_Status {
        if (version_code) *version_code = SANE_VERSION_CODE(1, 0, 0);
        std::lock_guard<std::mutex> lock(g_mutex);
        g_sane_device.model = kModel;
        initialize_lifetime();
        return SANE_STATUS_GOOD;
    });
}

OB4800_EXPORT void sane_opticbook4800_exit(void)
{
    // No handle remains; SANE forbids sane_cancel() after sane_exit().
    shutdown_backend();
}

OB4800_EXPORT SANE_Status sane_opticbook4800_get_devices(const SANE_Device*** list, SANE_Bool)
{
    return guarded("sane_get_devices", [&]() -> SANE_Status {
        if (!list) return SANE_STATUS_INVAL;
        *list = device_present() ? g_list_present : g_list_empty;
        return SANE_STATUS_GOOD;
    });
}

OB4800_EXPORT SANE_Status sane_opticbook4800_open(SANE_String_Const name, SANE_Handle* handle)
{
    return guarded("sane_open", [&]() -> SANE_Status {
        if (!handle) return SANE_STATUS_INVAL;
        if (name && *name && std::strcmp(name, g_sane_device.name) != 0) return SANE_STATUS_INVAL;
        std::lock_guard<std::mutex> lock(g_mutex);
        if (g_device) return SANE_STATUS_DEVICE_BUSY;
        if (!device_present()) return SANE_STATUS_INVAL;
        g_cancel.open();
        // Two statements: the acquirer is owned before the Device is allocated.
        std::unique_ptr<saneapi::Acquirer> acquirer(new BackendAcquirer());
        g_device.reset(new saneapi::Device(std::move(acquirer), g_cancel));
        g_open_handle.store(g_device.get());
        *handle = g_device.get();
        return SANE_STATUS_GOOD;
    });
}

OB4800_EXPORT void sane_opticbook4800_close(SANE_Handle handle)
{
    guarded_void("sane_close", [&] {
        std::lock_guard<std::mutex> lock(g_mutex);
        if (!device_of(handle)) return;
        destroy_device_unlocked();
    });
}

OB4800_EXPORT const SANE_Option_Descriptor*
sane_opticbook4800_get_option_descriptor(SANE_Handle handle, SANE_Int option)
{
    // Pure array lookup in the handle; cannot throw.
    auto* device = device_of(handle);
    return device ? device->descriptor(option) : nullptr;
}

OB4800_EXPORT SANE_Status sane_opticbook4800_control_option(SANE_Handle handle, SANE_Int option,
                                                          SANE_Action action, void* value,
                                                          SANE_Int* info)
{
    return guarded("sane_control_option", [&]() -> SANE_Status {
        auto* device = device_of(handle);
        return device ? device->control(option, action, value, info) : SANE_STATUS_INVAL;
    });
}

OB4800_EXPORT SANE_Status sane_opticbook4800_get_parameters(SANE_Handle handle,
                                                          SANE_Parameters* params)
{
    return guarded("sane_get_parameters", [&]() -> SANE_Status {
        auto* device = device_of(handle);
        return device ? device->parameters(params) : SANE_STATUS_INVAL;
    });
}

OB4800_EXPORT SANE_Status sane_opticbook4800_start(SANE_Handle handle)
{
    // Serialize worker replacement with close/exit, even while start
    // waits for the previous page's return. The worker and sane_cancel
    // do not take this mutex.
    return guarded("sane_start", [&]() -> SANE_Status {
        std::lock_guard<std::mutex> lock(g_mutex);
        auto* device = device_of(handle);
        return device ? device->start() : SANE_STATUS_INVAL;
    });
}

OB4800_EXPORT SANE_Status sane_opticbook4800_read(SANE_Handle handle, SANE_Byte* data,
                                                SANE_Int max_length, SANE_Int* length)
{
    if (length) *length = 0;
    const SANE_Status status = guarded("sane_read", [&]() -> SANE_Status {
        auto* device = device_of(handle);
        return device ? device->read(data, max_length, length) : SANE_STATUS_INVAL;
    });
    // An error never reports delivered bytes.
    if (status != SANE_STATUS_GOOD && length) *length = 0;
    return status;
}

OB4800_EXPORT void sane_opticbook4800_cancel(SANE_Handle handle)
{
    // Async-signal-safe: no lock, no allocation, no access to the handle's
    // memory; atomic operations and one nonblocking pipe write only.
    if (handle && handle == g_open_handle.load()) g_cancel.request();
}

OB4800_EXPORT SANE_Status sane_opticbook4800_set_io_mode(SANE_Handle handle, SANE_Bool non_blocking)
{
    return guarded("sane_set_io_mode", [&]() -> SANE_Status {
        auto* device = device_of(handle);
        return device ? device->set_io_mode(non_blocking) : SANE_STATUS_INVAL;
    });
}

OB4800_EXPORT SANE_Status sane_opticbook4800_get_select_fd(SANE_Handle handle, SANE_Int* fd)
{
    return guarded("sane_get_select_fd", [&]() -> SANE_Status {
        auto* device = device_of(handle);
        return device ? device->select_fd(fd) : SANE_STATUS_INVAL;
    });
}
