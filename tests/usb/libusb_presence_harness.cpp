// SPDX-License-Identifier: GPL-2.0-or-later

/** Offline regression for the production descriptor-only presence poller. */
#include "../../sane/standalone/opticbook4800_libusb_presence.h"

#include <cassert>
#include <cstdio>

struct libusb_context {};
struct libusb_device { bool scanner; std::uint8_t address; };

namespace {
libusb_context context;
libusb_device scanner{true, 8}, other{false, 2}, second{true, 9};
libusb_device* devices[] = {&scanner, &other, nullptr};
int init_calls = 0, exit_calls = 0, list_calls = 0, free_calls = 0;
bool active = false, fail_init = false, fail_list = false;
}

extern "C" {
int libusb_init(libusb_context** result)
{
    assert(!active);
    ++init_calls;
    if (fail_init) return -1;
    active = true;
    *result = &context;
    return 0;
}
void libusb_exit(libusb_context* ctx)
{
    assert(active && ctx == &context);
    active = false;
    ++exit_calls;
}
ssize_t libusb_get_device_list(libusb_context* ctx, libusb_device*** result)
{
    assert(active && ctx == &context);
    ++list_calls;
    if (fail_list) return -1;
    *result = devices;
    return 2;
}
void libusb_free_device_list(libusb_device** list, int unref)
{
    assert(list == devices && unref == 1);
    ++free_calls;
}
int libusb_get_device_descriptor(libusb_device* device, libusb_device_descriptor* result)
{
    *result = {};
    if (device->scanner) {
        result->idVendor = 0x07b3;
        result->idProduct = 0x1301;
    }
    return 0;
}
std::uint8_t libusb_get_bus_number(libusb_device*) { return 1; }
std::uint8_t libusb_get_device_address(libusb_device* device) { return device->address; }
}

int main()
{
    using opticbook4800::LibusbPresence;
    unsigned id = 999;
    {
        LibusbPresence presence;
        assert(init_calls == 0);
        fail_init = true;
        assert(presence.enumerate(id) == SANE_STATUS_IO_ERROR && id == 0);
        assert(init_calls == 1 && exit_calls == 0 && list_calls == 0);
        fail_init = false;
        for (int i = 0; i < 40; ++i)
            assert(presence.enumerate(id) == SANE_STATUS_GOOD && id == 0x108);
        assert(init_calls == 2 && exit_calls == 0 && list_calls == 40 && free_calls == 40);
        devices[0] = &other;
        assert(presence.enumerate(id) == SANE_STATUS_GOOD && id == 0);
        scanner.address = 11;
        devices[0] = &scanner;
        assert(presence.enumerate(id) == SANE_STATUS_GOOD && id == 0x10b);
        devices[1] = &second;
        assert(presence.enumerate(id) == SANE_STATUS_IO_ERROR && id == 0);
        devices[1] = &other;
        assert(presence.enumerate(id) == SANE_STATUS_GOOD && id == 0x10b);
        assert(init_calls == 2 && exit_calls == 0 && list_calls == 44 && free_calls == 44);
        fail_list = true;
        assert(presence.enumerate(id) == SANE_STATUS_IO_ERROR && id == 0);
        assert(init_calls == 2 && exit_calls == 1 && !active);
        fail_list = false;
        assert(presence.enumerate(id) == SANE_STATUS_GOOD && id == 0x10b);
        assert(init_calls == 3 && exit_calls == 1 && list_calls == 46 && free_calls == 45);
    }
    assert(exit_calls == 2 && !active);
    {
        LibusbPresence unopened;
    }
    assert(init_calls == 3 && exit_calls == 2);
    {
        LibusbPresence reopened;
        assert(reopened.enumerate(id) == SANE_STATUS_GOOD && id == 0x10b);
    }
    assert(init_calls == 4 && exit_calls == 3 && list_calls == 47 && free_calls == 46);
    std::puts("LIBUSB_PRESENCE_OK");
}
