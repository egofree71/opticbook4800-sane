// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Fake libusb backend for executable live-path tests without hardware.
 *
 * Implements only the APIs used by the V0 diagnostic. Any unexpected vendor
 * request counts as a violation; the fake never contacts the USB bus.
 */

#include <libusb-1.0/libusb.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>

struct libusb_context {};
struct libusb_device { int id; };
struct libusb_device_handle {};

static libusb_context fake_context;
static libusb_device scanner_one{1};
static libusb_device scanner_two{2};
static libusb_device unrelated{3};
static libusb_device_handle fake_handle;
static libusb_device* devices[4];
static int opens = 0;
static int controls = 0;
static int invalid_controls = 0;
static int closes = 0;

static bool scenario(const char* name)
{
    const char* current = std::getenv("OB_FAKE_MODE");
    return current != nullptr && std::strcmp(current, name) == 0;
}

static void report()
{
    std::fprintf(stderr, "FAKE opens=%d controls=%d invalid=%d closes=%d\n",
                 opens, controls, invalid_controls, closes);
}

extern "C" {

int libusb_init(libusb_context** context)
{
    std::atexit(report);
    *context = &fake_context;
    return 0;
}
void libusb_exit(libusb_context*) {}

ssize_t libusb_get_device_list(libusb_context*, libusb_device*** list)
{
    devices[0] = scenario("missing") ? &unrelated : &scanner_one;
    devices[1] = scenario("duplicate") ? &scanner_two : &unrelated;
    devices[2] = nullptr;
    *list = devices;
    return 2;
}
void libusb_free_device_list(libusb_device**, int) {}
uint8_t libusb_get_bus_number(libusb_device*) { return 7; }
uint8_t libusb_get_device_address(libusb_device*) { return 12; }
int libusb_get_device_descriptor(libusb_device* device, libusb_device_descriptor* d)
{
    if (scenario("descriptor_error")) return -1;
    std::memset(d, 0, sizeof(*d));
    if (device->id == 1 || device->id == 2) {
        d->idVendor = 0x07b3;
        d->idProduct = 0x1301;
    }
    return 0;
}
int libusb_open(libusb_device*, libusb_device_handle** handle)
{
    ++opens;
    if (scenario("open_error")) return -3;
    *handle = &fake_handle;
    return 0;
}
void libusb_close(libusb_device_handle*) { ++closes; }

int libusb_get_active_config_descriptor(libusb_device*, libusb_config_descriptor** result)
{
    if (scenario("config_error")) return -1;
    static const libusb_interface_descriptor alt = {9, 4, 0, 0, 0, 0xff, 0, 0, 0};
    static const libusb_interface iface = {&alt, 1};
    static libusb_config_descriptor config = {9, 2, 0, 1, 1, 0, 0, 0, &iface};
    if (scenario("empty_interface")) config.bNumInterfaces = 0;
    if (scenario("missing_altsetting")) {
        static libusb_interface broken = {nullptr, 0};
        config.interface = &broken;
    }
    *result = &config;
    return 0;
}
void libusb_free_config_descriptor(libusb_config_descriptor*) {}
int libusb_kernel_driver_active(libusb_device_handle*, int iface)
{
    if (iface != 0) return -1;
    if (scenario("bound_driver")) return 1;
    if (scenario("unknown_driver")) return -12;
    return 0;
}

int libusb_control_transfer(libusb_device_handle*, uint8_t request_type,
                            uint8_t request, uint16_t value, uint16_t index,
                            unsigned char* bytes, uint16_t length,
                            unsigned int timeout)
{
#if defined(OPTICBOOK4800_TEST_FIRST_WRITE)
    const char* mode = std::getenv("OB_FAKE_MODE");
    if (mode != nullptr && std::strncmp(mode, "reg06_", 6) == 0) {
        const int step = ++controls;
        const bool read = step != 3;
        const unsigned int address = step == 1 || step == 4 ? 0x0622 : 0x4122;
        if (step > 5 || request_type != (read ? 0xc0 : 0x40) ||
            request != 0x04 || value != (read ? 0x008e : 0x0083) ||
            index != (read ? address : 0) || length != 2 || timeout != 500 ||
            (!read && (bytes[0] != 0x06 || bytes[1] != 0xf0))) {
            ++invalid_controls;
            return -2;
        }
        if ((scenario("reg06_write_error") && step == 3) ||
            (scenario("reg06_after_timeout") && step == 4) ||
            (scenario("reg06_post_timeout") && step == 5)) return -7;
        if (scenario("reg06_write_short") && step == 3) return 1;
        if (!read) return 2;
        bytes[0] = step == 1 ? (scenario("reg06_baseline_high") ? 0xf0 : 0x00) :
                   step == 2 ? (scenario("reg06_busy") ? 0x49 : 0x48) :
                   step == 4 ? (scenario("reg06_mismatch") ? 0x00 : 0xf0) : 0xd8;
        bytes[1] = ((scenario("reg06_pre_marker") && step == 1) ||
                    (scenario("reg06_after_marker") && step == 4)) ? 0x00 : 0x55;
        return 2;
    }
    ++controls;
    if (request_type != 0x40 || request != 0x04 || value != 0x0083 ||
        index != 0 || length != 2 || timeout != 500 ||
        bytes[0] != 0x03 ||
        bytes[1] != (scenario("cycle") || scenario("cycle_on_error") ||
                     scenario("cycle_off_error") || scenario("cycle_on_short") ||
                     scenario("cycle_off_short") ? (controls == 1 ? 0x10 : 0x00) : 0x00)) {
        ++invalid_controls;
        return -2;
    }
    if (scenario("write_error") || (scenario("cycle_on_error") && controls == 1) ||
        (scenario("cycle_off_error") && controls == 2)) return -7;
    if (scenario("write_short") || (scenario("cycle_on_short") && controls == 1) ||
        (scenario("cycle_off_short") && controls == 2)) return 1;
    return 2;
#else
    if (scenario("snapshot") || scenario("snapshot_bad_marker")) {
        // Independent expected baseline order, exactly one control-IN per register.
        static const unsigned int regs[] = {
            0x01,0x02,0x03,0x05,0x06,0x0b,0x16,0x18,0x1d,0x38,0x39,0x6a,0x6b,
            0x6c,0x6d,0x6e,0x6f,0x80,0x9d,0xa2,0xa6,0xa7,0xa8,0xa9,0x40,0x41
        };
        const int i = controls++;
        if (i >= 26 || request_type != 0xc0 || request != 0x04 ||
            value != 0x008e || index != ((regs[i] << 8) | 0x22) ||
            length != 2 || timeout != 500) {
            ++invalid_controls;
            return -2;
        }
        bytes[0] = static_cast<unsigned char>(regs[i]);
        bytes[1] = scenario("snapshot_bad_marker") && i == 20 ? 0x00 : 0x55;
        return 2;
    }
    static const unsigned int indices[] = {0x4122, 0x4022, 0x0622, 0x0000};
    const int i = controls++;
    if (i >= 4 || request_type != 0xc0 ||
        request != (i == 3 ? 0x0c : 0x04) ||
        value != 0x008e || index != indices[i] ||
        length != (i == 3 ? 1 : 2) || timeout != 500) {
        ++invalid_controls;
        return -2;
    }
    if ((scenario("timeout") && i == 0) ||
        (scenario("late_timeout") && i == 2)) return -7;
    if ((scenario("short") && i == 0) ||
        (scenario("late_short") && i == 2)) return 1;
    bytes[0] = static_cast<unsigned char>(i == 0 ? 0xf8 : i);
    if (i != 3) bytes[1] = (scenario("bad_marker") && i == 0) ||
        (scenario("late_bad_marker") && i == 2) ? 0 : 0x55;
    return length;
#endif
}

} // extern "C"
