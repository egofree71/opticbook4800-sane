// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Offline regression: host pause after every control-IN of the real
 *        libusb transport (`LibusbTransactions`).
 *
 * The standard runtime is linked
 * against the recording libusb below: one synthetic 07b3:1301 device whose
 * transfers are timestamped. Nothing can reach a real scanner. Checks:
 *  - every request that follows a control-IN (success or STALL) starts at
 *    least opticbook4800_usb::kControlInRecovery after it returned;
 *  - every transport call is exactly one libusb call (no hidden retry) and
 *    its result, including LIBUSB_ERROR_PIPE, is returned unchanged.
 * Only lower bounds on time are asserted: the test cannot be made flaky by
 * a slow machine.
 */
#include "../../sane/backend/opticbook4800/opticbook4800_scan_runtime.h"
using namespace opticbook4800;

#include <cstdlib>
#include <iostream>
#include <vector>

struct libusb_context { int unused; };
struct libusb_device { int unused; };
struct libusb_device_handle { int unused; };

namespace {

using Clock = std::chrono::steady_clock;

struct Call {
    bool control_in;
    Clock::time_point entered, returned;
    int result;
};

libusb_context g_context{};
libusb_device g_device{};
libusb_device* g_list[2] = {&g_device, nullptr};
libusb_device_handle g_handle{};
std::vector<Call> g_calls;
unsigned g_control_in_count = 0;
unsigned g_stall_on_control_in = 0;   ///< 1-based; 0 = never.

void check(bool condition, const char* message)
{
    if (!condition) {
        std::cerr << "FAIL: " << message << "\n";
        std::exit(1);
    }
}

} // namespace

extern "C" {
int libusb_init(libusb_context** context) { *context = &g_context; return 0; }
uint8_t libusb_get_bus_number(libusb_device*) { return 1; }
uint8_t libusb_get_device_address(libusb_device*) { return 1; }
void libusb_exit(libusb_context*) {}
ssize_t libusb_get_device_list(libusb_context*, libusb_device*** list)
{
    *list = g_list;
    return 1;
}
void libusb_free_device_list(libusb_device**, int) {}
int libusb_get_device_descriptor(libusb_device*, libusb_device_descriptor* descriptor)
{
    *descriptor = libusb_device_descriptor{};
    descriptor->idVendor = 0x07b3;
    descriptor->idProduct = 0x1301;
    return 0;
}
int libusb_open(libusb_device*, libusb_device_handle** handle) { *handle = &g_handle; return 0; }
void libusb_close(libusb_device_handle*) {}
int libusb_kernel_driver_active(libusb_device_handle*, int) { return 0; }
int libusb_claim_interface(libusb_device_handle*, int) { return 0; }
int libusb_release_interface(libusb_device_handle*, int) { return 0; }
int libusb_control_transfer(libusb_device_handle*, uint8_t type, uint8_t, uint16_t, uint16_t,
                            unsigned char* data, uint16_t length, unsigned int)
{
    Call call{(type & 0x80) != 0, Clock::now(), {}, static_cast<int>(length)};
    if (call.control_in) {
        ++g_control_in_count;
        if (g_control_in_count == g_stall_on_control_in) {
            call.result = -9;                       // LIBUSB_ERROR_PIPE (STALL)
        } else if (length >= 2) {
            data[0] = 0x22;
            data[1] = 0x55;
        }
    }
    call.returned = Clock::now();
    g_calls.push_back(call);
    return call.result;
}
int libusb_bulk_transfer(libusb_device_handle*, unsigned char, unsigned char*, int length,
                         int* transferred, unsigned int)
{
    const auto now = Clock::now();
    g_calls.push_back(Call{false, now, now, 0});
    *transferred = length;
    return 0;
}
}

int main()
{
    g_stall_on_control_in = 3;
    unsigned transport_calls = 0;
    {
        LibusbTransactions usb;
        unsigned char reg[2]{};
        unsigned char core[1]{};
        std::uint8_t pair[2]{0x0d, 0x07};
        std::uint8_t bulk[64]{};
        // Back-to-back reads as in the E1 read-back, a STALL among them,
        // then a write, a USB-core read and a bulk transfer.
        for (unsigned i = 0; i < 5; ++i) {
            const int result = usb.control_in(0xc0, 0x04, 0x008e,
                                              static_cast<std::uint16_t>(((0x10 + i) << 8) | 0x22),
                                              reg, 2, 500);
            ++transport_calls;
            check(result == (i == 2 ? -9 : 2), "control-IN result not returned unchanged");
        }
        check(usb.control_out(0x40, 0x04, 0x0083, 0, pair, 2, 500) == 2, "write result");
        ++transport_calls;
        check(usb.control_in(0xc0, 0x0c, 0x008e, 0x0020, core, 1, 500) == 1, "core read");
        ++transport_calls;
        check(usb.bulk_in(0x81, bulk, sizeof bulk, 500) == static_cast<int>(sizeof bulk),
              "bulk result");
        ++transport_calls;
    }
    check(g_calls.size() == transport_calls, "a transport call issued a hidden retry");
    unsigned paced = 0;
    for (std::size_t i = 0; i + 1 < g_calls.size(); ++i) {
        if (!g_calls[i].control_in) continue;
        const auto idle = g_calls[i + 1].entered - g_calls[i].returned;
        check(idle >= opticbook4800_usb::kControlInRecovery,
              "a request followed a control-IN sooner than 100 us");
        ++paced;
    }
    // Five register reads (one STALLed) and the USB-core read precede another request.
    check(paced == 6, "unexpected number of control-IN transfers");
    std::cout << "OPTICBOOK4800_USB_PACING_OK " << paced << " control-IN gaps >= "
              << opticbook4800_usb::kControlInRecovery.count() << " us\n";
    return 0;
}
