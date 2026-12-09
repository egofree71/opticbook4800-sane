// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Test-only libusb stubs for LibusbButtonSource; never touches USB.
 *
 * Checks that one read is enumerate/open/claim/one interrupt IN of one byte
 * on 0x83/release/close, that a refused claim transfers nothing, and that no
 * control or bulk transfer is ever issued. Synthetic cases; the endpoint and
 * the codes are the observed Windows ones (docs/HARDWARE.md).
 */
#include "../../sane/standalone/opticbook4800_libusb_buttons.h"

// Observed (USB, Windows) panel codes and the bounded endpoint read.
static_assert(opticbook4800::saneapi::kButtonCodes[0] == 0x20 &&
              opticbook4800::saneapi::kButtonCodes[1] == 0x08 &&
              opticbook4800::saneapi::kButtonCodes[2] == 0x04 &&
              opticbook4800::saneapi::kButtonCodes[3] == 0x40, "panel codes changed");
static_assert(opticbook4800::saneapi::kButtonReadTimeoutMs == 32,
              "button read timeout changed");

#include <cstdio>
#include <cstring>
#include <string>

struct libusb_context {};
struct libusb_device { std::uint16_t vendor, product; };
struct libusb_device_handle {};

namespace {
libusb_context context;
libusb_device devices[3] = {{0x1d6b, 0x0002}, {0x07b3, 0x1301}, {0x07b3, 0x1301}};
libusb_device* list[4] = {nullptr, nullptr, nullptr, nullptr};
libusb_device_handle handle;
int device_count = 2;          // the hub and one scanner
int open_result = 0, kernel_driver = 0, claim_result = 0;
int transfer_result = -7, transfer_count = 0;
unsigned char transfer_byte = 0;
int opens = 0, closes = 0, claims = 0, releases = 0, interrupts = 0, forbidden = 0;
unsigned last_timeout = 0;
int failures = 0;

void check(bool ok, const char* what)
{
    if (!ok) {
        std::fprintf(stderr, "FAILED: %s\n", what);
        ++failures;
    }
}
}

extern "C" {
int libusb_init(libusb_context** out) { *out = &context; return 0; }
void libusb_exit(libusb_context*) {}
ssize_t libusb_get_device_list(libusb_context*, libusb_device*** out)
{
    for (int i = 0; i < device_count; ++i) list[i] = &devices[i];
    list[device_count] = nullptr;
    *out = list;
    return device_count;
}
void libusb_free_device_list(libusb_device**, int) {}
uint8_t libusb_get_bus_number(libusb_device*) { return 1; }
uint8_t libusb_get_device_address(libusb_device*) { return 2; }
int libusb_get_device_descriptor(libusb_device* device, libusb_device_descriptor* d)
{
    std::memset(d, 0, sizeof *d);
    d->idVendor = device->vendor;
    d->idProduct = device->product;
    return 0;
}
int libusb_open(libusb_device*, libusb_device_handle** out)
{
    ++opens;
    if (open_result != 0) return open_result;
    *out = &handle;
    return 0;
}
void libusb_close(libusb_device_handle*) { ++closes; }
int libusb_kernel_driver_active(libusb_device_handle*, int) { return kernel_driver; }
int libusb_claim_interface(libusb_device_handle*, int number)
{
    check(number == 0, "interface 0 only");
    ++claims;
    return claim_result;
}
int libusb_release_interface(libusb_device_handle*, int) { ++releases; return 0; }
int libusb_interrupt_transfer(libusb_device_handle*, unsigned char endpoint, unsigned char* data,
                              int length, int* transferred, unsigned int timeout)
{
    ++interrupts;
    check(endpoint == 0x83 && length == 1, "one byte from interrupt IN 0x83 only");
    check(claims > releases, "transfer only while the interface is claimed");
    last_timeout = timeout;
    *transferred = transfer_count;
    if (transfer_count == 1) data[0] = transfer_byte;
    return transfer_result;
}
int libusb_control_transfer(libusb_device_handle*, uint8_t, uint8_t, uint16_t, uint16_t,
                            unsigned char*, uint16_t, unsigned int) { ++forbidden; return -1; }
int libusb_bulk_transfer(libusb_device_handle*, unsigned char, unsigned char*, int, int*,
                         unsigned int) { ++forbidden; return -1; }
}

int main(int argc, char** argv)
{
    using opticbook4800::LibusbButtonSource;
    using Kind = opticbook4800::saneapi::ButtonRead::Kind;
    if (argc != 2) return 2;
    LibusbButtonSource source(argv[1], true);
    {
        opticbook4800::ScannerLock held(argv[1], true);
        auto busy = source.read_event(32);
        check(busy.kind == Kind::BUSY && opens == 0, "shared lock prevents USB polling");
    }

    auto read = source.read_event(32);
    check(read.kind == Kind::NONE && last_timeout == 32 && claims == 1 && releases == 1 &&
          opens == 1 && closes == 1, "timeout: no event, interface released, handle closed");

    transfer_result = 0; transfer_count = 1; transfer_byte = 0x20;
    read = source.read_event(32);
    check(read.kind == Kind::EVENT && read.code == 0x20 && releases == claims, "color event");

    transfer_result = -7; transfer_count = 1; transfer_byte = 0x08;
    read = source.read_event(32);
    check(read.kind == Kind::EVENT && read.code == 0x08, "a byte received with a timeout is kept");

    transfer_result = -9; transfer_count = 0;
    read = source.read_event(32);
    check(read.kind == Kind::ERROR && read.detail.find("-9") != std::string::npos &&
          releases == claims && closes == opens, "STALL: error, no retry, released");

    const int transfers = interrupts;
    claim_result = -6;
    read = source.read_event(32);
    check(read.kind == Kind::BUSY && interrupts == transfers && closes == opens,
          "claimed elsewhere: BUSY without transfer");
    claim_result = -3;
    read = source.read_event(32);
    check(read.kind == Kind::ERROR && interrupts == transfers, "claim refused: error");
    claim_result = 0;

    const int claimed = claims;
    kernel_driver = 1;
    read = source.read_event(32);
    check(read.kind == Kind::ERROR && claims == claimed && closes == opens,
          "kernel driver bound: no claim");
    kernel_driver = 0;

    open_result = -3;
    read = source.read_event(32);
    check(read.kind == Kind::ERROR && claims == claimed, "open refused (permissions)");
    open_result = 0;

    device_count = 1;
    const int opened = opens;
    read = source.read_event(32);
    check(read.kind == Kind::ERROR && opens == opened, "scanner absent: nothing opened");
    device_count = 3;
    read = source.read_event(32);
    check(read.kind == Kind::ERROR && opens == opened, "two scanners: nothing opened");

    check(forbidden == 0, "no control or bulk transfer");
    if (failures) return 1;
    std::puts("OPTICBOOK4800_LIBUSB_BUTTONS_OK");
    return 0;
}
