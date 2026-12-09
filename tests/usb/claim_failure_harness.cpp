// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Test-only libusb stubs for LibusbTransactions' claim; never touches USB.
 *
 * A refused claim of interface 0 throws ScannerClaimFailed (a
 * std::runtime_error, so every generic handler still sees a refusal) with the
 * unchanged message; a permission error is still ScannerUsbAccessDenied, which
 * is not a ScannerClaimFailed; the handle is closed and no transfer is issued.
 * The backend retries only on ScannerClaimFailed (opticbook4800_sane_backend.cpp).
 * Successful claims also check the descriptor diagnostic, without extra reads.
 */
#include <libusb-1.0/libusb.h>

#include "../../sane/backend/opticbook4800/opticbook4800_usb_transport.h"
#include "../../sane/backend/opticbook4800/opticbook4800_log.h"

#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>

struct libusb_context {};
struct libusb_device { std::uint16_t vendor, product; };
struct libusb_device_handle {};

namespace {
libusb_context context;
libusb_device scanner = {0x07b3, 0x1301};
libusb_device* list[2] = {&scanner, nullptr};
libusb_device_handle handle;
int claim_result = 0;
int opens = 0, closes = 0, claims = 0, releases = 0, transfers = 0;
int failures = 0;
int descriptor_reads = 0;
std::uint16_t revision = 0x0605, usb_version = 0x0200;

class LogCapture final : public opticbook4800::logging::FileSink {
public:
    void append(const std::string& line) noexcept override
    {
        try { text += line; } catch (...) {}
    }
    std::string text;
};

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
ssize_t libusb_get_device_list(libusb_context*, libusb_device*** out) { *out = list; return 1; }
void libusb_free_device_list(libusb_device**, int) {}
int libusb_get_device_descriptor(libusb_device* device, libusb_device_descriptor* d)
{
    ++descriptor_reads;
    std::memset(d, 0, sizeof *d);
    d->idVendor = device->vendor;
    d->idProduct = device->product;
    d->bcdDevice = revision;
    d->bcdUSB = usb_version;
    d->iSerialNumber = 3;
    return 0;
}
uint8_t libusb_get_bus_number(libusb_device*) { return 1; }
uint8_t libusb_get_device_address(libusb_device*) { return 2; }
int libusb_open(libusb_device*, libusb_device_handle** out) { ++opens; *out = &handle; return 0; }
void libusb_close(libusb_device_handle*) { ++closes; }
int libusb_kernel_driver_active(libusb_device_handle*, int) { return 0; }
int libusb_claim_interface(libusb_device_handle*, int) { ++claims; return claim_result; }
int libusb_release_interface(libusb_device_handle*, int) { ++releases; return 0; }
int libusb_control_transfer(libusb_device_handle*, uint8_t, uint8_t, uint16_t, uint16_t,
                            unsigned char*, uint16_t, unsigned int) { ++transfers; return -1; }
int libusb_bulk_transfer(libusb_device_handle*, unsigned char, unsigned char*, int, int*,
                         unsigned int) { ++transfers; return -1; }
}

int main()
{
    using namespace opticbook4800;
    LogCapture sink;
    logging::attach_file(&sink);
    // Another handle holds the interface (LIBUSB_ERROR_BUSY): the retryable type.
    claim_result = -6;
    bool claim_failed = false, other = false;
    std::string message;
    try {
        LibusbTransactions usb;
    } catch (const ScannerClaimFailed& error) {
        claim_failed = true;
        message = error.what();
    } catch (...) {
        other = true;
    }
    check(claim_failed && !other, "BUSY claim throws ScannerClaimFailed");
    check(message == kClaimFailure && !message.empty(), "message unchanged");
    check(opens == 1 && closes == 1 && transfers == 0, "handle closed, nothing transferred");

    // The same condition is still a std::runtime_error for generic handlers.
    bool refusal = false;
    try {
        LibusbTransactions usb;
    } catch (const std::runtime_error&) {
        refusal = true;
    }
    check(refusal, "ScannerClaimFailed is a std::runtime_error");

    // Permission denied is a different, non-retried refusal.
    claim_result = -3;   // LIBUSB_ERROR_ACCESS
    bool denied = false, retryable = false;
    try {
        LibusbTransactions usb;
    } catch (const ScannerClaimFailed&) {
        retryable = true;
    } catch (const ScannerUsbAccessDenied&) {
        denied = true;
    }
    check(denied && !retryable, "ACCESS claim is ScannerUsbAccessDenied, not retried");

    // A communication failure must not be mistaken for another client.
    claim_result = -1;
    retryable = false;
    try {
        LibusbTransactions usb;
    } catch (const ScannerClaimFailed&) {
        retryable = true;
    } catch (const std::runtime_error&) {
        // Expected: no retry.
    }
    check(!retryable, "other claim failure is not scanner busy");
    check(releases == 0 && transfers == 0, "never released what was not claimed");

    check(sink.text.empty(), "no successful-open record for refused claims");

    // A successful claim reports exactly the selected device's descriptor,
    // even at the default console level, without another descriptor read.
    claim_result = 0;
    const int previous_reads = descriptor_reads;
    {
        LibusbTransactions usb;
    }
    check(descriptor_reads == previous_reads + 1, "one descriptor read per open");
    const std::string first = "INFO usb: USB device: 07b3:1301, bcdDevice=0x0605, bcdUSB=0x0200\n";
    const auto first_pos = sink.text.find(first);
    check(first_pos != std::string::npos &&
          sink.text.find(first, first_pos + first.size()) == std::string::npos,
          "exactly one revision record per successful claim");

    // Do not assume the tested revision, or block a different one.
    sink.text.clear();
    revision = 0x0606;
    usb_version = 0x0210;
    {
        LibusbTransactions usb;
    }
    check(descriptor_reads == previous_reads + 2 && transfers == 0 && releases == 2,
          "new revision accepted, no extra descriptors or transfers");
    check(sink.text.find("INFO usb: USB device: 07b3:1301, bcdDevice=0x0606, bcdUSB=0x0210\n")
          != std::string::npos, "actual revision and USB version on next claim");
    check(sink.text.find("Serial") == std::string::npos, "no serial information");
    logging::detach_file(&sink);

    if (failures) return 1;
    std::puts("CLAIM_FAILURE_OK");
    return 0;
}
