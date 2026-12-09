// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Offline fake libusb for strict E1 request and failure-path tests.
 *
 * Rejects unexpected request types and tracks writes without USB hardware.
 */
#include <libusb-1.0/libusb.h>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>

struct libusb_context {};
struct libusb_device { int id; };
struct libusb_device_handle {};
namespace {
libusb_context context;
libusb_device scanner{1}, unrelated{2}, duplicate{3};
libusb_device_handle handle;
libusb_device* devices[4]{};
std::array<unsigned char, 256> registers{};
int opens = 0, closes = 0, reads = 0, writes = 0, core_writes = 0, sdram_writes = 0, invalid = 0;
int selectors = 0, afe_data_writes = 0, mode_writes = 0, period_writes = 0, latch_writes = 0;
int ahb_headers = 0, ahb_acks = 0, bulk_reads = 0, claims = 0, releases = 0;
unsigned char selected_afe = 0;
std::array<unsigned short, 8> afe_words{{0x112, 0x080, 0x000, 0x031, 0x040, 0x100, 0x0aa, 0x1ff}};
bool mode(const char* value)
{
    const auto* current = std::getenv("OB_E1_FAKE");
    return current && std::strcmp(current, value) == 0;
}
bool auto_mode()
{
    const auto* current = std::getenv("OB_E1_FAKE");
    return current && std::strncmp(current, "auto_", 5) == 0;
}
bool staged_initial_state()
{
    return mode("auto_stage_staged") || mode("auto_stage_bad_latch") ||
           mode("auto_stage_motor") || mode("auto_stage_counter_nonzero") ||
           mode("auto_stage_restore_latch_error") ||
           mode("auto_stage_restore_latch_mismatch") ||
           mode("auto_stage_restore_period_error") ||
           mode("auto_stage_restore_mode_error");
}
bool afe_mode()
{
    const auto* current = std::getenv("OB_E1_FAKE");
    return current && (std::strncmp(current, "afe_", 4) == 0 || auto_mode());
}
void report()
{
    std::fprintf(stderr, "E1FAKE opens=%d closes=%d reads=%d writes=%d core=%d sdram=%d invalid=%d selectors=%d afe_data=%d mode_writes=%d period_writes=%d latch_writes=%d ahb=%d ack=%d bulk=%d claims=%d releases=%d\n",
                 opens, closes, reads, writes, core_writes, sdram_writes, invalid, selectors, afe_data_writes, mode_writes, period_writes, latch_writes,
                 ahb_headers, ahb_acks, bulk_reads, claims, releases);
}
}
extern "C" {
uint8_t libusb_get_bus_number(libusb_device*) { return 1; }
uint8_t libusb_get_device_address(libusb_device*) { return 1; }

int libusb_init(libusb_context** out)
{
    std::atexit(report);
    registers.fill(0);
    afe_words = {{0x112, 0x080, 0x000, 0x031, 0x040, 0x100, 0x0aa, 0x1ff}};
    if (mode("afe_write_good") || mode("afe_write_initial_nonzero") ||
        mode("afe_write_usb_error") || mode("afe_write_stale_readback") ||
        mode("afe_write_wrong_afe_mode") || mode("afe_write_state_change")) {
        afe_words.fill(0);
        if (mode("afe_write_initial_nonzero")) afe_words[0] = 0x070;
    }
    if (auto_mode()) afe_words.fill(0);
    // Post-corrected E1 is the idle state for AFE-only tests.
    if (afe_mode() && !mode("auto_cold") && !mode("auto_write_error"))
        registers[0xa2] = 0x0f;
    if (mode("auto_mode_counter_before")) registers[0x4d] = 0x01;
    if (mode("auto_period_counter_before")) registers[0x4d] = 0x01;
    if (mode("auto_counter_nonzero")) {
        // Synthetic status counters: test 21-bit and 20-bit reconstruction.
        registers[0x49] = 0x23;
        registers[0x4a] = 0x45;
        registers[0x4b] = 0x03;
        registers[0x4c] = 0x21;
        registers[0x4d] = 0x00;
    }
    registers[0x40] = 0xf0;
    registers[0x0b] = mode("wrong_clock") ? 0x4a : 0x01;
    if (mode("dirty_gpio")) registers[0x6e] = 0x2d;
    registers[0x41] = mode("wrong_home") ? 0x40 : 0x48;
    if (mode("dirty")) { registers[0x06] = 0xf0; registers[0x41] = 0xd8; }
    if (std::getenv("OB_E1_FAKE") &&
        (std::strncmp(std::getenv("OB_E1_FAKE"), "sdram_t1_", 9) == 0 ||
         std::strcmp(std::getenv("OB_E1_FAKE"), "sdram_t0") == 0)) {
        registers[0x01] = 0x22;
        registers[0x02] = mode("sdram_t1_busy") ? 0x78 : 0x48;
        registers[0x03] = 0x00;
        registers[0x06] = 0xf0;
        registers[0x0b] = 0x4a;
        registers[0x9d] = 0x04;
        registers[0xa2] = mode("sdram_t1_a2ready") ? 0x0f : 0x00;
        registers[0x41] = 0xd8;
    }
    if (mode("sdram_disable_error") || mode("sdram_disable_mismatch") ||
        mode("sdram_refresh_error") || mode("sdram_enable_error") ||
        mode("sdram_verify_mismatch")) {
        // E1 apply starts from the physical cold state in these scenarios.
        registers[0x0b] = 0x01;
    }
    if (mode("auto_cold") || mode("auto_write_error") ||
        mode("sdram_disable_error") || mode("sdram_disable_mismatch") ||
        mode("sdram_refresh_error") || mode("sdram_enable_error") ||
        mode("sdram_verify_mismatch")) {
        // Synthetic copy of the physically observed cold 25-register baseline.
        registers[0xa2] = 0x00;
        registers[0x03] = 0x8f;
        registers[0x05] = 0x40;
        registers[0x16] = 0x33;
        registers[0x18] = 0x10;
        registers[0x1d] = 0x04;
        registers[0x38] = 0x2a;
        registers[0x39] = 0x30;
        registers[0xa6] = 0x1e;
        registers[0xa8] = 0x04;
    }
    if (afe_mode() && !mode("auto_cold") && !mode("auto_write_error") &&
        !mode("auto_unknown")) {
        registers[0x01] = mode("afe_scan") ? 0x23 : 0x22;
        registers[0x02] = 0x48;
        registers[0x04] = mode("afe_write_wrong_afe_mode") ? 0x12 : 0x22;
        registers[0x03] = 0x00;
        registers[0x06] = 0xf0;
        registers[0x0b] = mode("afe_wrong_clock") ? 0x01 : 0x4a;
        registers[0x6e] = 0x2d;
        registers[0x6f] = 0x80;
        registers[0x41] = mode("afe_busy") ? 0xda : 0xd8;
        if (mode("afe_scan")) registers[0x40] = 0xf1;
        if (auto_mode()) {
            // Synthetic post-E1 values: no actual E1 write was needed.
            registers[0x05] = 0x48;
            registers[0x16] = 0x3b;
            registers[0x18] = 0x10;
            registers[0x1d] = 0x9a;
            registers[0x38] = 0x2a;
            registers[0x39] = 0xf8;
            const unsigned char e1_latch[6] = {0x01, 0x04, 0x06, 0x09, 0x0c, 0x0f};
            for (unsigned i = 0; i < 6; ++i) registers[0x52+i] = e1_latch[i];
            registers[0x58] = 0x21;
            registers[0x59] = 0x00;
            registers[0x6a] = 0x04;
            registers[0x6b] = 0x30;
            registers[0x6c] = 0xff;
            registers[0x6d] = 0xff;
            registers[0x80] = 0xff;
            registers[0x9d] = 0x04;
            registers[0xa2] = mode("auto_e1_legacy") ? 0x00 : 0x0f;
            registers[0xa6] = 0x1c;
            registers[0xa7] = 0x8f;
            registers[0xa8] = 0x0c;
            registers[0xa9] = 0x04;
        }
        if (mode("auto_ready_dirty")) registers[0x02] = 0x78;
        if (mode("auto_latch_dirty")) registers[0x53] = 0xff;
        if (mode("auto_latch_wrong_58")) registers[0x58] = 0x19;
        if (mode("auto_period_dirty_profile")) registers[0x39] = 0x77;
        if (mode("auto_ready_wrong_afe")) registers[0x04] = 0x12;
        if (staged_initial_state()) {
            registers[0x06] = 0x10;
            registers[0x38] = 0x0d;
            registers[0x39] = 0xac;
            const unsigned char latch[6] = {0x06, 0x08, 0x0a, 0x00, 0x02, 0x04};
            for (unsigned i = 0; i < 6; ++i) registers[0x52+i] = latch[i];
            if (mode("auto_stage_bad_latch")) registers[0x55] = 0x01;
            if (mode("auto_stage_motor")) registers[0x40] |= 2;
            if (mode("auto_stage_counter_nonzero")) registers[0x4d] = 1;
        }
        if (mode("auto_stage_partial")) registers[0x06] = 0x10;
    }
    *out = &context;
    return 0;
}
void libusb_exit(libusb_context*) {}
ssize_t libusb_get_device_list(libusb_context*, libusb_device*** out)
{
    devices[0] = mode("missing") ? &unrelated : &scanner;
    devices[1] = mode("duplicate") ? &duplicate : &unrelated;
    devices[2] = nullptr;
    *out = devices;
    return 2;
}
void libusb_free_device_list(libusb_device**, int) {}
int libusb_get_device_descriptor(libusb_device* dev, libusb_device_descriptor* desc)
{
    std::memset(desc, 0, sizeof(*desc));
    if (dev != &unrelated) { desc->idVendor = 0x07b3; desc->idProduct = 0x1301; }
    return 0;
}
int libusb_open(libusb_device*, libusb_device_handle** out)
{
    ++opens;
    if (mode("open_error")) return -3;
    *out = &handle;
    return 0;
}
void libusb_close(libusb_device_handle*) { ++closes; }
int libusb_get_active_config_descriptor(libusb_device*, libusb_config_descriptor** out)
{
    static libusb_interface_descriptor alt{9, 4, 0, 0, 0, 0xff, 0, 0, 0};
    static libusb_interface iface{&alt, 1};
    static libusb_config_descriptor config{9, 2, 0, 1, 1, 0, 0, 0, &iface};
    *out = &config;
    return 0;
}
void libusb_free_config_descriptor(libusb_config_descriptor*) {}
int libusb_kernel_driver_active(libusb_device_handle*, int)
{
    return (mode("bound_driver") || mode("afe_bound_driver")) ? 1 : 0;
}
int libusb_claim_interface(libusb_device_handle*, int number)
{
    ++claims;
    if (number != 0) {
        ++invalid; return -2;
    }
    return 0;
}
int libusb_release_interface(libusb_device_handle*, int number)
{
    ++releases;
    if (number != 0) { ++invalid; return -2; }
    return 0;
}
int libusb_bulk_transfer(libusb_device_handle*, unsigned char endpoint,
                         unsigned char* data, int length, int* transferred,
                         unsigned int timeout)
{
    ++bulk_reads;
    if (endpoint != 0x81 || length != 4 || timeout != 2000 ||
        ahb_headers != 1 || ahb_acks != 1 || claims != 1) {
        ++invalid; return -2;
    }
    if (mode("sdram_t1_timeout")) {
        *transferred = 0;
        return -7;
    }
    *transferred = mode("sdram_t1_short") ? 2 : 4;
    for (int i = 0; i < *transferred; ++i) data[i] = static_cast<unsigned char>(0x30 + i);
    return 0;
}
int libusb_control_transfer(libusb_device_handle*, uint8_t type, uint8_t request,
                            uint16_t value, uint16_t index, unsigned char* payload,
                            uint16_t length, unsigned int timeout)
{
    if (type == 0xc0 && request == 0x0c && value == 0x008e &&
        index == 0x0020 && length == 1 && timeout == 500) {
        ++ahb_acks;
        if (ahb_headers != 1) { ++invalid; return -2; }
        payload[0] = mode("sdram_t1_ack_error") ? 0x00 : 0x55;
        return 1;
    }
    if (type == 0x40 && request == 0x04 && value == 0x0082 &&
        index == 0 && length == 8 && timeout == 500) {
        ++ahb_headers;
        const unsigned char expected[8] = {0, 0, 0, 1, 4, 0, 0, 0};
        if (ahb_headers != 1 || std::memcmp(payload, expected, 8) != 0) {
            ++invalid; return -2;
        }
        return mode("sdram_t1_descriptor_error") ? -7 : 8;
    }
    if (type == 0xc0) {
        ++reads;
        if (request != 4 || value != 0x8e || (index & 0xff) != 0x22 ||
            length != 2 || timeout != 500) { ++invalid; return -2; }
        if (mode("first_read_error") && reads == 1) return -7;
        const auto address = index >> 8;
        if (mode("auto_counter_read_error") && address == 0x44) return -7;
        if (mode("afe_data_read_error") && selectors && address == 0x47)
            return -7;
        if (address > 0xff) { ++invalid; return -2; }
        unsigned char result = registers[address];
        if (afe_mode()) {
            if (address == 0x41) {
                if (mode("afe_busy_after") && selectors) result |= 0x02;
                if (mode("afe_state_change") && selectors) result |= 0x01;
                if (mode("afe_write_state_change") && afe_data_writes) result |= 0x01;
            }
            if (mode("afe_selector_mismatch") && selectors && address == 0x50)
                result = 0x0f;
            if (address == 0x46 && selectors)
                result = mode("afe_invalid_high") ? 0x03 : afe_words[selected_afe] >> 8;
            if (address == 0x47 && selectors) result = afe_words[selected_afe] & 0xff;
        }
        if (mode("mismatch") && writes == 4 && address == 0x0b)
            result = 0x00;
        if (mode("gpio_direction_mismatch") && writes == 4 && address == 0x6e)
            result = 0x00;
        if (mode("sdram_disable_mismatch") && sdram_writes == 1 && address == 0x0b)
            result = 0x4a;
        if (mode("sdram_verify_mismatch") && sdram_writes == 3 && address == 0xa2)
            result = 0x00;
        if (mode("gpio_a8_direction_mismatch") && writes == 4 && address == 0xa8)
            result = 0x00;
        if (writes == 4) {
            // Synthetic external levels: GPIO port reads are not latch reads.
            if (address == 0x6c) result = 0xff;
            if (address == 0x6d) result = 0xff;
            if (address == 0xa6) result = 0x1e;
            if (address == 0xa8 && !mode("gpio_a8_direction_mismatch")) result = 0x0d;
        }
        payload[0] = result;
        payload[1] = (mode("bad_marker") && reads == 1) ? 0 : 0x55;
        return 2;
    }
    if (type == 0x40 && request == 0x04 && value == 0x83 &&
        afe_mode() && length == 2 && payload[0] == 0x06) {
        ++mode_writes;
        const bool restore_first = staged_initial_state();
        if (index != 0 || timeout != 500 ||
            mode_writes > (restore_first ? 1 : 2) ||
            payload[1] != (restore_first ? 0xf0 :
                            (mode_writes == 1 ? 0x10 : 0xf0)) ||
            (restore_first && (period_writes != 1 || latch_writes != 1))) {
            ++invalid;
            return -2;
        }
        if (mode("auto_mode_write_error") && mode_writes == 1) return -7;
        if (mode("auto_mode_restore_error") && mode_writes == 2) return -7;
        if (mode("auto_stage_restore_mode_error") && mode_writes == 1) return -7;
        if (!(mode("auto_mode_readback_mismatch") && mode_writes == 1))
            registers[0x06] = payload[1];
        if (mode("auto_mode_counter_after") && mode_writes == 1)
            registers[0x4d] = 1;
        if (mode("auto_mode_motor_flag") && mode_writes == 1)
            registers[0x40] |= 0x02;
        if (mode("auto_period_change_on_mode") && mode_writes == 1)
            registers[0x39] = 0x11;
        return length;
    }
    if (type == 0x40 && request == 0x04 && value == 0x83 &&
        afe_mode() && length == 4 && payload[0] == 0x38) {
        ++period_writes;
        const unsigned char expected[2][4] = {
            {0x38, 0x0d, 0x39, 0xac}, {0x38, 0x2a, 0x39, 0xf8}
        };
        const bool restore_first = staged_initial_state();
        const unsigned n = restore_first ? 1 : static_cast<unsigned>(period_writes-1);
        if (index != 0 || timeout != 500 ||
            period_writes > (restore_first ? 1 : 2) ||
            mode_writes != (restore_first ? 0 : 1) ||
            (restore_first && latch_writes != 1) ||
            std::memcmp(payload, expected[n], 4) != 0) {
            ++invalid;
            return -2;
        }
        if ((mode("auto_period_write_error") && period_writes == 1) ||
            (mode("auto_period_restore_error") && period_writes == 2) ||
            (mode("auto_stage_restore_period_error") && period_writes == 1))
            return -7;
        if (!((mode("auto_period_readback_mismatch") && period_writes == 1) ||
              (mode("auto_period_restore_mismatch") && period_writes == 2))) {
            registers[0x38] = payload[1];
            registers[0x39] = payload[3];
        }
        if (mode("auto_period_counter_after") && period_writes == 1)
            registers[0x4d] = 1;
        if (mode("auto_period_motor_flag") && period_writes == 1)
            registers[0x40] |= 2;
        return 4;
    }
    if (type == 0x40 && request == 0x04 && value == 0x83 &&
        afe_mode() && length == 12 && payload[0] == 0x52) {
        ++latch_writes;
        const unsigned char expected[2][12] = {
            {0x52, 0x06, 0x53, 0x08, 0x54, 0x0a,
             0x55, 0x00, 0x56, 0x02, 0x57, 0x04},
            {0x52, 0x01, 0x53, 0x04, 0x54, 0x06,
             0x55, 0x09, 0x56, 0x0c, 0x57, 0x0f}
        };
        const bool restore_first = staged_initial_state();
        const unsigned n = restore_first ? 1 : static_cast<unsigned>(latch_writes-1);
        if (index != 0 || timeout != 500 ||
            latch_writes > (restore_first ? 1 : 2) ||
            mode_writes != (restore_first ? 0 : 1) ||
            period_writes != (restore_first ? 0 : 1) ||
            std::memcmp(payload, expected[n], 12) != 0) {
            ++invalid;
            return -2;
        }
        if ((mode("auto_latch_write_error") && latch_writes == 1) ||
            (mode("auto_latch_restore_error") && latch_writes == 2) ||
            (mode("auto_stage_restore_latch_error") && latch_writes == 1))
            return -7;
        for (unsigned i = 0; i < 12; i += 2)
            registers[payload[i]] = payload[i+1];
        if (mode("auto_latch_readback_mismatch") && latch_writes == 1)
            registers[0x54] ^= 1;
        if (mode("auto_latch_restore_mismatch") && latch_writes == 2)
            registers[0x54] ^= 1;
        if (mode("auto_stage_restore_latch_mismatch") && latch_writes == 1)
            registers[0x54] ^= 1;
        if (mode("auto_latch_counter_after") && latch_writes == 1)
            registers[0x4d] = 1;
        if (mode("auto_latch_motor_after") && latch_writes == 1)
            registers[0x40] |= 2;
        return 12;
    }
    // Distinct three-write SDRAM boot, strictly after both USB-core writes.
    // Fail before changing the synthetic register on uncertain transfers.
    if (type == 0x40 && request == 0x04 && value == 0x83 &&
        index == 0 && length == 2 && timeout == 500 && core_writes == 2 &&
        (payload[0] == 0x0b || payload[0] == 0xa2)) {
        constexpr unsigned char addresses[3]{0x0b, 0xa2, 0x0b};
        constexpr unsigned char values[3]{0x42, 0x0f, 0x4a};
        if (sdram_writes >= 3 || payload[0] != addresses[sdram_writes] ||
            payload[1] != values[sdram_writes] || writes != 4) {
            ++invalid;
            return -2;
        }
        ++sdram_writes;
        if ((mode("sdram_disable_error") && sdram_writes == 1) ||
            (mode("sdram_refresh_error") && sdram_writes == 2) ||
            (mode("sdram_enable_error") && sdram_writes == 3))
            return -7;
        registers[payload[0]] = payload[1];
        return 2;
    }
    if (type == 0x40 && request == 0x04 && value == 0x83 &&
        afe_mode() && (length == 2 || length == 6)) {
        const auto* scenario = std::getenv("OB_E1_FAKE");
        const bool first_write = scenario && std::strncmp(scenario, "afe_write_", 10) == 0;
        if (length == 6 && first_write) {
            ++afe_data_writes;
            const unsigned char exact[6] = {0x51, 0x00, 0x3a, 0x00, 0x3b, 0x70};
            if (index != 0 || timeout != 500 || afe_data_writes > 1 ||
                std::memcmp(payload, exact, 6) != 0) { ++invalid; return -2; }
            if (mode("afe_write_usb_error")) return -7;
            if (!mode("afe_write_stale_readback")) afe_words[0] = 0x070;
            return 6;
        }
        ++selectors;
        if (index != 0 || length != 2 || timeout != 500 ||
            selectors > (first_write ? 2 : 8) || payload[0] != 0x50 ||
            payload[1] != (first_write ? 0 : selectors - 1)) {
            ++invalid;
            return -2;
        }
        if (mode("afe_selector_error") && selectors == 2) return -7;
        selected_afe = payload[1];
        registers[0x50] = selected_afe;
        return 2;
    }
    if (type == 0x40 && request == 0x0c) {
        ++core_writes;
        if (writes != 4 || core_writes > 2 || value != 0x8c ||
            index != (core_writes == 1 ? 0x10 : 0x13) ||
            length != 1 || payload[0] != 0x0c || timeout != 500) {
            ++invalid; return -2;
        }
        if (mode("core_error") && core_writes == 2) return -7;
        return 1;
    }
    if (type == 0x40) {
        ++writes;
        static const unsigned expected_counts[4] = {32, 32, 32, 7};
        if (request != 4 || value != 0x83 || index != 0 || timeout != 500 ||
            writes > 4 || length != 2 * expected_counts[writes-1]) {
            ++invalid; return -2;
        }
        for (unsigned i = 0; i < length; i += 2) {
            const auto a = payload[i], v = payload[i+1];
            if (a == 0x0f || a == 0x0e || (a == 0x03 && v != 0x00) ||
                (a == 0x01 && (v & 1)) || (a == 0x02 && v != 0x48)) {
                ++invalid; return -2;
            }
        }
        if ((mode("write_error") || mode("auto_write_error")) && writes == 2) return -7;
        for (unsigned i = 0; i < length; i += 2)
            registers[payload[i]] = payload[i+1];
        if (registers[0x06] == 0xf0) registers[0x41] = 0xd8;
        if (writes == 4 && (registers[0x02] != 0x48 ||
                            registers[0x03] != 0x00 ||
                            registers[0x3e] != 0x00 || registers[0x3f] != 0x01 ||
                            registers[0x6a] != 0x04 ||
                            registers[0x6b] != 0x30 || registers[0x6e] != 0x2d ||
                            registers[0x80] != 0xff)) {
            ++invalid;
            return -2;
        }
        return length;
    }
    ++invalid;
    return -2;
}
}
