// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Standalone OpticBook 4800 passive USB diagnostic (disabled by default).
 *
 * Default builds print the proposed read plan and cannot open USB devices.
 * An explicitly enabled, Linux-only libusb build adds a guarded live mode;
 * four physical status/core reads succeeded in the Linux owner test.
 * The optional E1 baseline snapshot uses the existing admission read list.
 */

#include "opticbook4800_usb_diag_core.h"

#include <iomanip>
#include <iostream>
#include <string>
#include <sstream>

#if defined(OPTICBOOK4800_ENABLE_LIVE_USB)
#if !defined(__linux__)
#error "Live USB probing is supported on Linux only"
#endif
#include <libusb-1.0/libusb.h>
#include "../sane/backend/opticbook4800/opticbook4800_scan_journal.h"
#include "../sane/backend/opticbook4800/opticbook4800_usb_pacing.h"
#include <memory>
#include <set>
#include <stdexcept>
#endif

namespace diag = opticbook4800_usb_diag;

static void print_plan()
{
    std::cout << "OpticBook 4800 / 07b3:1301 - V0 CONTROL-IN PLAN (not executed)\n";
    for (const auto& spec : diag::probe_allowlist()) {
        std::cout << "  " << spec.name << ": bmRequestType=0x" << std::hex
                  << std::setw(2) << std::setfill('0')
                  << static_cast<unsigned int>(spec.request_type)
                  << " bRequest=0x" << std::setw(2)
                  << static_cast<unsigned int>(spec.request)
                  << " wValue=0x" << std::setw(4) << spec.value
                  << " wIndex=0x" << std::setw(4) << spec.index
                  << std::dec << " length=" << static_cast<unsigned int>(spec.length)
                  << " timeout=" << diag::kTransferTimeoutMs << "ms\n";
    }
    std::cout << "--live reads REG41 only; --live-status reads all four once in order.\n"
              << "--live-snapshot reads the existing 26-register E1 baseline once.\n"
              << "No motor actions, initialization, USB reset, or SANE access.\n";
}

#if defined(OPTICBOOK4800_ENABLE_LIVE_USB)
namespace {

struct ContextCleanup {
    void operator()(libusb_context* context) const noexcept { libusb_exit(context); }
};
struct DeviceListCleanup {
    void operator()(libusb_device** list) const noexcept {
        if (list != nullptr) libusb_free_device_list(list, 1);
    }
};
struct HandleCleanup {
    void operator()(libusb_device_handle* handle) const noexcept {
        if (handle != nullptr) libusb_close(handle);
    }
};
struct ConfigCleanup {
    void operator()(libusb_config_descriptor* config) const noexcept {
        if (config != nullptr) libusb_free_config_descriptor(config);
    }
};

class LibusbReadOnly final : public diag::ReadOnlyTransport {
public:
    explicit LibusbReadOnly(libusb_device_handle* handle) : handle_(handle) {}

    diag::TransferResult read(std::size_t probe_index) override
    {
        diag::TransferResult result;
        if (probe_index >= diag::kTotalProbeCount)
            return result;
        const auto spec = diag::probe_spec(probe_index);
        // Only the fixed V0 and E1 baseline read allowlists.
        // libusb_control_transfer returns bytes transferred or a negative error.
        result.transferred = libusb_control_transfer(
            handle_, spec.request_type, spec.request, spec.value, spec.index,
            result.data.data(), spec.length, diag::kTransferTimeoutMs);
        opticbook4800_usb::wait_after_control_in(std::chrono::steady_clock::now());
        return result;
    }

private:
    libusb_device_handle* handle_;
};

void check_kernel_drivers(libusb_device* device, libusb_device_handle* handle)
{
    libusb_config_descriptor* raw_config = nullptr;
    const int config_status = libusb_get_active_config_descriptor(device, &raw_config);
    if (config_status != LIBUSB_SUCCESS || raw_config == nullptr)
        throw std::runtime_error("Unable to inspect active configuration");
    std::unique_ptr<libusb_config_descriptor, ConfigCleanup> config(raw_config);

    if (config->bNumInterfaces == 0 || config->interface == nullptr)
        throw std::runtime_error("Invalid active interface descriptor");

    std::set<int> interfaces;
    for (int i = 0; i < config->bNumInterfaces; ++i) {
        const auto& iface = config->interface[i];
        if (iface.num_altsetting <= 0 || iface.altsetting == nullptr)
            throw std::runtime_error("Invalid alternate interface descriptor");
        for (int alt = 0; alt < iface.num_altsetting; ++alt)
            interfaces.insert(iface.altsetting[alt].bInterfaceNumber);
    }
    if (interfaces.empty())
        throw std::runtime_error("Active configuration has no interfaces");

    // Software policy: refuse existing bindings and even unsupported driver
    // queries. Do NOT detach, claim, reconfigure, or reset the device.
    for (const int interface_number : interfaces) {
        const int status = libusb_kernel_driver_active(handle, interface_number);
        if (status != 0)
            throw std::runtime_error("Kernel driver bound or driver state unknown");
    }
}

int run_live(bool inspect_only, diag::ProbeScope scope)
{
    // Enumeration alone sends no vendor request. Actual register reads
    // share the exclusive scanner lock with the backend and buttons.
    std::unique_ptr<opticbook4800::ScannerLock> lock;
    if (!inspect_only) {
#if defined(OPTICBOOK4800_DIAG_FIXTURE_DIRECTORY)
        lock.reset(new opticbook4800::ScannerLock(OPTICBOOK4800_DIAG_FIXTURE_DIRECTORY, true));
#else
        lock.reset(new opticbook4800::ScannerLock(opticbook4800::kStateDirectory));
#endif
    }
    libusb_context* raw_context = nullptr;
    if (libusb_init(&raw_context) != LIBUSB_SUCCESS)
        throw std::runtime_error("libusb initialization failed");
    std::unique_ptr<libusb_context, ContextCleanup> context(raw_context);

    libusb_device** raw_list = nullptr;
    const ssize_t count = libusb_get_device_list(context.get(), &raw_list);
    if (count < 0 || (count > 0 && raw_list == nullptr))
        throw std::runtime_error("USB enumeration failed");
    std::unique_ptr<libusb_device*, DeviceListCleanup> list(raw_list);

    libusb_device* scanner = nullptr;
    for (ssize_t i = 0; i < count; ++i) {
        libusb_device_descriptor descriptor{};
        if (libusb_get_device_descriptor(list.get()[i], &descriptor) != LIBUSB_SUCCESS)
            throw std::runtime_error("Cannot verify every USB device descriptor");
        if (descriptor.idVendor == diag::kVendorId &&
            descriptor.idProduct == diag::kProductId) {
            if (scanner != nullptr)
                throw std::runtime_error("Multiple matching scanners; refusing to choose");
            scanner = list.get()[i];
        }
    }
    if (scanner == nullptr)
        throw std::runtime_error("No OpticBook 4800 (07b3:1301) found");

    if (inspect_only) {
        // No device handle and no vendor control transfer in this mode.
        std::cout << "OpticBook 4800 present at USB bus "
                  << static_cast<unsigned int>(libusb_get_bus_number(scanner))
                  << ", address "
                  << static_cast<unsigned int>(libusb_get_device_address(scanner))
                  << "; device not opened; no vendor read attempted.\n";
        return 0;
    }

    libusb_device_handle* raw_handle = nullptr;
    if (libusb_open(scanner, &raw_handle) != LIBUSB_SUCCESS || raw_handle == nullptr)
        throw std::runtime_error("Opening device failed; no read attempted");
    std::unique_ptr<libusb_device_handle, HandleCleanup> handle(raw_handle);
    check_kernel_drivers(scanner, handle.get());

    LibusbReadOnly transport(handle.get());
    // Software policy: --live preserves the already tested single-read path.
    // --live-status explicitly opts into the fixed four-read sequence;
    // --live-snapshot opts into the standard E1 baseline read list.
    const diag::ProbeReport report = diag::run_probe(transport, scope);
    if (!report.complete) {
        std::cerr << "Probe aborted: " << report.error
                  << "; no retry or recovery command sent.\n";
        return 1;
    }
    const bool snapshot = scope == diag::ProbeScope::BaselineSnapshot;
    const auto first = snapshot ? diag::kProbeCount : 0;
    const auto end = snapshot ? diag::kTotalProbeCount :
                     scope == diag::ProbeScope::FullAllowlist ? diag::kProbeCount : 1;
    for (std::size_t i = first; i < end; ++i) {
        const auto spec = diag::probe_spec(i);
        std::ostringstream name;
        if (snapshot) name << "REG" << std::uppercase << std::hex << std::setw(2)
                           << std::setfill('0') << (spec.index >> 8);
        else name << spec.name;
        std::cout << name.str() << " = 0x" << std::hex << std::setw(2)
                  << std::setfill('0')
                  << static_cast<unsigned int>(report.values[i].byte)
                  << std::dec << " (raw controller report)\n";
    }
    return 0;
}

} // namespace
#endif

int main(int argc, char** argv)
{
    if (argc == 1 || (argc == 2 && std::string(argv[1]) == "--plan")) {
        print_plan();
        return 0;
    }
#if defined(OPTICBOOK4800_ENABLE_LIVE_USB)
    if (argc == 3 &&
        (std::string(argv[1]) == "--live" ||
         std::string(argv[1]) == "--live-status" ||
         std::string(argv[1]) == "--live-snapshot" ||
         std::string(argv[1]) == "--inspect") &&
        std::string(argv[2]) == "--confirm-07b3-1301") {
        try {
            return run_live(std::string(argv[1]) == "--inspect",
                            std::string(argv[1]) == "--live-snapshot" ? diag::ProbeScope::BaselineSnapshot :
                            std::string(argv[1]) == "--live-status" ? diag::ProbeScope::FullAllowlist :
                            diag::ProbeScope::FirstStatusOnly);
        } catch (const std::exception& ex) {
            std::cerr << "Probe aborted: " << ex.what() << '\n';
            return 1;
        }
    }
#else
    if (argc >= 2 && (std::string(argv[1]) == "--live" ||
                      std::string(argv[1]) == "--inspect" ||
                      std::string(argv[1]) == "--live-status" ||
                      std::string(argv[1]) == "--live-snapshot")) {
        std::cerr << "USB access is disabled at compile time. No device opened.\n";
        return 2;
    }
#endif
    std::cerr << "Usage: opticbook4800_usb_diag [--plan]"
              << " | [--inspect|--live|--live-status|--live-snapshot] --confirm-07b3-1301"
              << " (USB modes require explicit compile-time enabling)\n";
    return 2;
}
