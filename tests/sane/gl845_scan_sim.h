// SPDX-License-Identifier: GPL-2.0-or-later

#ifndef OPTICBOOK4800_TESTS_GL845_SCAN_SIM_H
#define OPTICBOOK4800_TESTS_GL845_SCAN_SIM_H

/**
 * @file
 * @brief Synthetic GL845 transport for multiresolution scan regressions.
 *
 * A deliberately small behavioural model: a register bank, the status
 * bits the path polls, a time base advanced only by pause_ms(), and the
 * AHB/bulk framing. It checks that the host sequence is self-consistent
 * and correctly ordered. It is NOT a model of the real motor, sensor or
 * firmware, and a passing run is no evidence of physical safety.
 *
 * Feeds started before the scan session first sets REG02.AGOHOME
 * (i.e. the LockPosition moves at REG02=0x18/0x1C) use a synthetic
 * kinematic model; the session feeds keep the 400-ms model. One step per
 * entry of the table uploaded to slot 3 (0.395-us tick, fitted to the
 * Windows timings), acceleration and deceleration of 4 x REG6A steps, the
 * plateau at entry 4 x REG6A - 1, a HOME edge at position 0 (HOME asserted
 * at position <= 0) and an ASIC stop on that edge only when it is met at
 * constant speed, after profile-dependent synthetic braking steps. This is the
 * hypothesis documented in sane/backend/opticbook4800/opticbook4800_lock_position.h; it is NOT
 * an observation of the real firmware.
 */
#include <cmath>

#include "../../sane/backend/opticbook4800/opticbook4800_scan_usb_port.h"
#include "../../sane/backend/opticbook4800/opticbook4800_e1_profile.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace gl845sim {

using namespace opticbook4800;

inline void check(bool condition, const char* description)
{
    if (!condition) throw std::runtime_error(description);
}

/** In-memory journal; can refuse one named event. */
struct MemoryJournal final : ScanMotionJournal {
    std::vector<std::string> events;
    std::string refuse;
    bool record(SessionEvent event) noexcept override
    {
        try {
            const std::string name = event_name(event);
            if (refuse == name) return false;
            events.push_back(name);
            return true;
        } catch (...) { return false; }
    }
    bool has(const char* event) const
    { return std::find(events.begin(), events.end(), event) != events.end(); }
};

struct Upload {
    std::uint32_t address;
    std::uint32_t logical_bytes;
    std::vector<std::uint8_t> bytes;
};

struct Gl845Sim final : ScanUsbTransactions {
    // ---- observable state ------------------------------------------------
    std::array<std::uint8_t, 256> regs{};
    std::array<std::uint16_t, 8> afe{};
    std::vector<std::string> log;      ///< Ordered high-level events.
    std::vector<Upload> uploads;
    std::vector<std::string> hazards;  ///< Host actions the model rejects.
    long position = 0;                 ///< Steps from the HOME edge (<= 0: HOME).
    unsigned long elapsed_ms = 0;
    unsigned moves = 0;                ///< REG0F=01 writes.
    unsigned control_outs = 0;
    unsigned powered_writes = 0;       ///< REG02 writes with MTRPWR set.
    unsigned core_writes = 0;          ///< USB-core 0x8C writes (E1 only).
    unsigned cancelled_images = 0;
    unsigned long cancel_tail_to_8d_ms = 0; ///< Synthetic elapsed time, not USB latency.
    unsigned long cancel_clear_ack_to_core_ms = 0; ///< Synthetic elapsed time.
    std::atomic<bool>* request_cancel = nullptr; ///< Raise after N bytes of main data.
    std::uint32_t cancel_after_bytes = 65536;
    bool cancel_during_calibration = false;
    bool cancel_during_init = false;
    bool cancel_during_lock = false;
    bool cancel_during_positioning = false;
    bool stall_positioning = false;
    std::array<long, 3> calibration_black_base{{-60, -940, -1330}}; ///< Synthetic black intercepts.
    std::array<long, 3> calibration_white{{11000, 14000, 12500}}; ///< Synthetic lit levels at PGA 0.
    bool absolute_image = false; ///< Standard SANE path; legacy fixtures use local byte offsets.
    unsigned first_main_bulk_delay_ms = 0; ///< Test-only real-time scheduling window.
    std::string prefix_gate; ///< Test-only release file after eight full image blocks.
    unsigned prefix_blocks = 8; ///< Number of full blocks before the synthetic gate.
    bool prefix_fault = false; ///< Test-only disconnect after the same prefix.
    int first_main_bulk_fault = 0; ///< One-shot: negative USB error, or 1 for a short read.
    bool fail_cancel_core = false;
    std::uint8_t cancel_completed_status = 0x12;
    int cancel_status_read_result = 1;
    unsigned cancel_status_reads = 0;
    unsigned cancel_busy_polls = 0;
    std::uint8_t cancel_busy_status = 0x1a;
    int cancel_tail_read_result = 512;
    unsigned unacked_writes = 0;       ///< Register writes without 0x20 read.
    unsigned lock_feeds = 0;           ///< Kinematic (LockPosition-style) feeds.
    long lock_min_position = 0;        ///< Deepest position behind the edge.

    // ---- fault injection -------------------------------------------------
    int fail_ack_after = -1;           ///< Nth 0x20 read returns 0x00.
    bool bad_marker = false;
    bool feed_never_ends = false;
    bool motor_never_starts = false;
    bool data_never_ready = false;
    // Step-specific faults (1-based totals over the life of this model):
    int stall_scan_start = -1;         ///< That scan start never gets data.
    int fail_bulk_of_read = -1;        ///< That AHB read's first bulk IN times out.
    int flat_black_from_read = -1;     ///< From that AHB read on, black ignores the offset.
    int stall_register_read = -1;      ///< That single-register read (1-based, all reads) STALLs (-9).
    int flip_register_read = -1;       ///< That single-register read returns its value XOR 0xFF.
    int throw_register_read = -1;      ///< That single-register read throws (software fault, not a USB error).
    int throw_kind = 0;                ///< 0 std::logic_error, 1 int (not derived from std::exception).
    unsigned register_reads = 0;       ///< Single-register reads (C0/04/008E).
    unsigned reads_at_timing_write = 0; ///< register_reads when REG06=0x10 was last written.
    unsigned reads_at_move = 0;         ///< register_reads at the last REG0F.
    bool home_lost_after_timing_write = false; ///< HOMESNR reads 0 once REG06=0x10 was written.
    /// From that register read on (1-based, all reads), reads of
    /// override_address answer the model value XOR override_xor; with
    /// override_once, only the first such read is altered.
    int override_from_read = -1;
    std::uint8_t override_address = 0;
    std::uint8_t override_xor = 0;
    bool override_once = false;
    unsigned scan_starts = 0;          ///< Stationary or moving scan starts.
    unsigned ahb_reads = 0;            ///< AHB image/calibration read headers.
    bool no_return_home = false;
    bool feed_flag_stuck_low = false;
    bool scan_finish_stuck_low = false;
    unsigned scan_finish_delay_ms = 40; // Synthetic delay after final image byte.
    bool bad_main_readback = false;
    bool finish_status_bad_marker = false;
    bool finish_powerbit_missing = false;
    int short_bulk_in_after = -1;      ///< Nth bulk IN returns one byte less.
    /// Synthetic case: the Nth (0-based) calibration or main-image bulk IN
    /// of at least 1024 bytes, a 512-byte multiple, completes one 512-byte
    /// packet short, as a well-formed USB short transfer would.
    int aligned_short_calibration_at = -1;
    int aligned_short_main_at = -1;
    int fail_upload_after = -1;        ///< Nth bulk OUT fails.
    unsigned upload_busy_reads = 1;    ///< 0x0A answers before 0x02.
    std::uint8_t pin_levels = 0xf7;    ///< REG6C reads pins, not the latch.
    bool vary_a6_input = false; ///< Readback input GPIO 0x10 differs from the written latch.
    /// The E1 tool sends its 4 chunks and 3 SDRAM writes without reading
    /// the 0x20 acknowledgement (physically validated). A test sets the
    /// exact number of such transfers it expects; any other is an error.
    unsigned unacked_write_budget = 0;
    // LockPosition model faults.
    // Alternate hypothesis for EnsureHome: the sensor edge may also be
    // honored during acceleration. Default remains the prior plateau model.
    bool home_stop_during_acceleration = false;
    bool home_stop_broken = false;     ///< ASIC never stops on the edge.
    int hide_home_after_moves = -1;    ///< Sensor reads 0 after this REG0F count.
    unsigned home_stop_delay_ms = 0;   ///< Late stop after the edge crossing.
    /// Deceleration after the edge. Windows reports HOME and idle within one
    /// 15-ms poll of the last moving sample: at most ~45 steps at full speed.
    double home_stop_steps = 30;
    // Hypothesis fitted to the observed Windows EnsureHome -> LockPosition
    // release interval (134–150 ms), not a measured Linux braking distance.
    // The fast HOME profile differs from the slow LockPosition reverse.
    double recovery_stop_steps = 280;
    double lock_speed = 6.0;           ///< Fallback steps/ms if no slot-3 table.
    /// Table tick fitted to the Windows LockPosition timings (docs/HARDWARE.md).
    static constexpr double kLockTickMs = 0.395e-3;
    bool incomplete_stop = false;      ///< Motor flag stays set after the stop.
    /// Automatic return parking behind the HOME edge (model; 0 keeps the
    /// historical "position == 0 after a scan" expectations).
    long agohome_park_depth = 0;
    std::uint32_t stale_valid_words = 0; ///< Reported in REG45 (buffer not empty).
    int ignore_writes_to = -1;         ///< This register keeps its old value.
    int fail_control_out_after = -1;   ///< Nth register/core control-OUT fails.
    int fail_control_out_status = -1;  ///< Synthetic libusb result for that failure.
    /// Register image at every REG0F, for sequence-conformity checks.
    std::vector<std::array<std::uint8_t, 256>> regs_at_move;

    Gl845Sim()
    {
        for (const auto& pair : kE1RegisterProfile) regs[pair.address] = pair.value;
        regs[0xa2] = 0x0f; // Synthetic post-corrected-E1 register image.
    }

    /** The observed Linux cold snapshot (power-on, before E1). */
    void set_cold_state()
    {
        regs.fill(0);
        const std::uint8_t cold[][2] = {
            {0x01, 0x00}, {0x02, 0x00}, {0x03, 0x8f}, {0x05, 0x40},
            {0x06, 0x00}, {0x0b, 0x01}, {0x16, 0x33}, {0x18, 0x10},
            {0x1d, 0x04}, {0x38, 0x2a}, {0x39, 0x30}, {0x6a, 0x00},
            {0x6b, 0x00}, {0x6e, 0x00}, {0x6f, 0x00}, {0x80, 0x00},
            {0x9d, 0x00}, {0xa7, 0x00}, {0xa9, 0x00}, {0xa2, 0x00},
            {0xa8, 0x00}
        };
        for (const auto& pair : cold) regs[pair[0]] = pair[1];
        powered_ = false;
        scanfsh_ready_ = false;
    }

    // ---- derived status --------------------------------------------------
    bool home() const
    {
        return position <= 0 &&
               !(hide_home_after_moves >= 0 && moves > static_cast<unsigned>(hide_home_after_moves));
    }
    bool active() const
    { return feed_ms_ > 0 || scanning_ || returning_ms_ > 0 || kin_active_; }
    std::uint8_t reg40() const
    { return static_cast<std::uint8_t>((home() ? 0x80 : 0) | 0x70 | (active() ? 0x03 : 0)); }
    std::uint8_t reg41() const
    {
        const auto value = static_cast<std::uint8_t>(
            (powered_ ? 0x80 : 0) | (available_ == 0 ? 0x40 : 0) |
            (feed_finished_ ? 0x20 : 0) |
            (!scanfsh_ready_ || (scanning_ && !(main_frame_done_ && scan_finish_ms_ == 0 &&
                             !scan_finish_stuck_low)) ? 0 : 0x10) |
            (home() ? 0x08 : 0) |
            ((regs[0x03] & 0x10) ? 0x04 : 0) | (active() ? 0x01 : 0));
        return main_frame_done_ && finish_powerbit_missing
               ? static_cast<std::uint8_t>(value & ~0x80u) : value;
    }
    std::uint32_t stage_bytes() const
    {
        const std::uint32_t start = static_cast<std::uint32_t>((regs[0x30] << 8) | regs[0x31]);
        const std::uint32_t end = static_cast<std::uint32_t>((regs[0x32] << 8) | regs[0x33]);
        const std::uint32_t lines = static_cast<std::uint32_t>(((regs[0x25] & 0x0f) << 16) | (regs[0x26] << 8) | regs[0x27]);
        // Datasheet (GL845 rev. 1.02, p. 27): REG04.FILTER != 0 selects one
        // channel (gray); BITSET (0x40) selects 16-bit samples.
        const std::uint32_t channels = (regs[0x04] & 0x0c) ? 1u : 3u;
        // Observed (USB, Windows 100/150/300 dpi): pixels = window x DPISET / 1200.
        const std::uint32_t dpiset = static_cast<std::uint32_t>((regs[0x2c] << 8) | regs[0x2d]);
        check(dpiset == 1200 || dpiset == 600 || dpiset == 400,
              "Unexpected DPISET at a data stage");
        return (end - start) * dpiset / 1200u * lines * channels *
               ((regs[0x04] & 0x40) ? 2u : 1u);
    }

    // ---- transport -------------------------------------------------------
    int control_in(std::uint8_t type, std::uint8_t request, std::uint16_t value,
                   std::uint16_t index, std::uint8_t* data, unsigned size,
                   unsigned timeout) override
    {
        check(type == 0xc0 && value == 0x008e && timeout == 500, "Wrong read framing");
        if (request == 0x04) {
            check(size == 2 && (index & 0xff) == 0x22, "Wrong register read");
            if (++register_reads == unsigned(throw_register_read) && throw_register_read > 0) {
                if (throw_kind == 1) throw 42;
                throw std::logic_error("injected software fault");
            }
            if (register_reads == unsigned(stall_register_read) && stall_register_read > 0)
                return -9;                       // LIBUSB_ERROR_PIPE: control STALL
            const auto address = static_cast<std::uint8_t>(index >> 8);
            data[0] = read_register(address);
            if (register_reads == unsigned(flip_register_read) && flip_register_read > 0)
                data[0] = static_cast<std::uint8_t>(data[0] ^ 0xff);
            if (override_from_read > 0 && register_reads >= unsigned(override_from_read) &&
                address == override_address && !(override_once && override_used_)) {
                data[0] = static_cast<std::uint8_t>(data[0] ^ override_xor);
                override_used_ = true;
            }
            data[1] = (bad_marker || (main_frame_done_ &&
                       finish_status_bad_marker && address == 0x41)) ? 0x00 : 0x55;
            return 2;
        }
        check(request == 0x0c && size == 1, "Wrong USB-core read");
        if (index == 0x20) {
            check(ack_pending_, "Acknowledgement read without a register write");
            ack_pending_ = false;
            data[0] = (fail_ack_after >= 0 && fail_ack_after-- == 0) ? 0x00 : 0x55;
            if (cancel_clear_ack_pending_) {
                cancel_clear_ack_pending_ = false;
                cancel_clear_ack_ms_ = elapsed_ms;
            }
            return 1;
        }
        if (cancel_core_pending_ && index == 0x18) {
            ++cancel_status_reads;
            if (cancel_status_read_result != 1) return cancel_status_read_result;
            if (cancel_busy_polls > 0) {
                --cancel_busy_polls;
                data[0] = cancel_busy_status;
                return 1;
            }
            cancel_core_pending_ = false;
            data[0] = cancel_completed_status;
            return 1;
        }
        if (image_cancelled_ && index == 0) {
            cancel_clear_ack_to_core_ms = elapsed_ms - cancel_clear_ack_ms_;
            data[0] = 0;
            return 1;
        }
        check(index == 0x18, "Unknown USB-core index");
        check(status_pending_, "AHB status read without a completed transfer");
        if (busy_left_ > 0) { --busy_left_; data[0] = 0x0a; return 1; }
        status_pending_ = false;
        data[0] = 0x02;
        return 1;
    }

    int control_out(std::uint8_t type, std::uint8_t request, std::uint16_t value,
                    std::uint16_t index, const std::uint8_t* data, unsigned size,
                    unsigned timeout) override
    {
        ++control_outs;
        if (type == 0x40 && request == 0x0c && value == 0x008d) {
            check(index == 0 && size == 1 && data[0] == 0 && timeout == 500 &&
                  main_started_ && scanning_ && read_left_ > 0 && last_bulk_size_ == 512 &&
                  !ack_pending_, "Unexpected cancellation command");
            cancel_tail_to_8d_ms = elapsed_ms - last_bulk_completed_ms_;
            if (fail_cancel_core) return -7;
            ++cancelled_images;
            read_left_ = 0;
            image_cancelled_ = cancel_core_pending_ = ack_pending_ = true;
            log.push_back("CANCEL AHB");
            return 1;
        }
        if ((type == 0x40 && request == 0x0c && value == 0x008c) ||
            (type == 0x40 && request == 0x04 && value == 0x0083))
            if (fail_control_out_after >= 0 && fail_control_out_after-- == 0) return fail_control_out_status;
        if (type == 0x40 && request == 0x0c && value == 0x008c) {
            // Observed (USB, Windows sessions; E1 tool): USB-core writes.
            check(size == 1 && data[0] == 0x0c && (index == 0x10 || index == 0x13) &&
                  timeout == 500, "Wrong USB-core write");
            check(pending_upload_ == 0 && read_left_ == 0, "USB-core write inside AHB");
            if (ack_pending_) consume_unacked();
            ++core_writes;
            char text[24];
            std::snprintf(text, sizeof text, "CORE %02x=0c", static_cast<unsigned>(index));
            log.push_back(text);
            return 1;
        }
        check(type == 0x40 && request == 0x04 && timeout >= 1 && timeout <= 10000,
              "Wrong control-OUT framing");
        if (ack_pending_) consume_unacked();
        check(pending_upload_ == 0 && read_left_ == 0, "Control-OUT inside an AHB transfer");
        if (value == 0x0083) {
            check(index == 0 && size >= 2 && size <= 64 && (size & 1) == 0,
                  "Wrong register write framing");
            if (size == 6 && data[0] == 0x51 && data[2] == 0x3a && data[4] == 0x3b) {
                check(data[1] < 8, "AFE address out of range");
                afe[data[1]] = static_cast<std::uint16_t>((data[3] << 8) | data[5]);
                char text[32];
                std::snprintf(text, sizeof text, "AFE %u=%03x", data[1], afe[data[1]]);
                log.push_back(text);
            } else {
                for (unsigned i = 0; i < size; i += 2) write_register(data[i], data[i + 1]);
            }
            ack_pending_ = true;
            return static_cast<int>(size);
        }
        check(value == 0x0082 && size == 8, "Wrong AHB framing");
        const std::uint32_t address = static_cast<std::uint32_t>(data[0] | (data[1] << 8) | (data[2] << 16)) |
                                      (std::uint32_t(data[3]) << 24);
        const std::uint32_t length = static_cast<std::uint32_t>(data[4] | (data[5] << 8) | (data[6] << 16)) |
                                     (std::uint32_t(data[7]) << 24);
        char text[48];
        if (index == 1) {
            check(!active() || (regs[0x01] & 1) == 0, "Upload during a scan");
            pending_upload_ = length;
            pending_address_ = address;
            return 8;
        }
        if (image_cancelled_ && index == 0 && address == 0x01000000 && length == 4) {
            check((regs[0x01] & 1) == 0, "Gamma cleanup before SCAN clear");
            read_left_ = read_total_ = 4;
            gamma_cleanup_ = ack_pending_ = true;
            log.push_back("CANCEL gamma read");
            return 8;
        }
        check((index == 0 || index == 8) && address == 0x10000000, "Unknown AHB read");
        check(scanning_ && available_ != 0, "AHB read before data is ready");
        check(length == stage_bytes(), "AHB read length differs from the staged window");
        check((index == 8) == ((regs[0x04] & 0x40) == 0), "Wrong AHB read index");
        read_left_ = length;
        read_total_ = length;
        ++ahb_reads;
        fail_next_bulk_in_ = fail_bulk_of_read > 0 && ahb_reads == unsigned(fail_bulk_of_read);
        ack_pending_ = true;   // Observed: 0x20 is read before the data.
        std::snprintf(text, sizeof text, "READ %u", static_cast<unsigned>(length));
        log.push_back(text);
        return 8;
    }

    int bulk_out(std::uint8_t endpoint, const std::uint8_t* data, std::size_t size,
                 unsigned timeout) override
    {
        check(endpoint == 0x02 && timeout >= 1 && timeout <= 10000, "Wrong OUT endpoint");
        check(pending_upload_ != 0 && size % 512 == 0 && size >= pending_upload_ &&
              size < pending_upload_ + 512, "Bulk OUT does not match its AHB header");
        if (fail_upload_after >= 0 && fail_upload_after-- == 0) return -1;
        if (active() && !scanning_) hazards.push_back("table upload while the motor moves");
        uploads.push_back({pending_address_, pending_upload_,
                           std::vector<std::uint8_t>(data, data + size)});
        char text[48];
        std::snprintf(text, sizeof text, "UP %08x %u", static_cast<unsigned>(pending_address_),
                      static_cast<unsigned>(pending_upload_));
        log.push_back(text);
        pending_upload_ = 0;
        status_pending_ = true;
        busy_left_ = upload_busy_reads;
        return static_cast<int>(size);
    }

    int bulk_in(std::uint8_t endpoint, std::uint8_t* data, std::size_t size,
                unsigned timeout) override
    {
        check(endpoint == 0x81 && timeout >= 1 && timeout <= 10000, "Wrong IN endpoint");
        check(!ack_pending_, "Bulk IN before the read-header acknowledgement");
        if (gamma_cleanup_) {
            check(size == 4 && read_left_ == 4, "Wrong cancel gamma read");
            std::fill(data, data + size, 0);
            gamma_cleanup_ = false;
            read_left_ = 0;
            return 4;
        }
        if (fail_next_bulk_in_) { fail_next_bulk_in_ = false; return -7; } // LIBUSB_ERROR_TIMEOUT
        // The device answers whole 512-byte packets or the exact remainder.
        check(size != 0 && size <= read_left_ && (size % 512 == 0 || size == read_left_),
              "Bulk IN size is neither a packet multiple nor the remainder");
        if (short_bulk_in_after >= 0 && short_bulk_in_after-- == 0) return -1;
        const bool wide = (regs[0x04] & 0x40) != 0;
        int& aligned_short = wide ? aligned_short_calibration_at : aligned_short_main_at;
        if (aligned_short >= 0 && size >= 1024 && size % 512 == 0 && aligned_short-- == 0)
            size -= 512;
        if (!wide && read_left_ == read_total_) {
            if (first_main_bulk_delay_ms)
                std::this_thread::sleep_for(std::chrono::milliseconds(first_main_bulk_delay_ms));
            if (first_main_bulk_fault) {
                const int fault = first_main_bulk_fault;
                first_main_bulk_fault = 0;
                if (fault < 0) return fault;
                std::fill(data, data + size - 1, 0);
                read_left_ -= static_cast<std::uint32_t>(size - 1);
                return static_cast<int>(size - 1);
            }
        }
        if (!wide && read_total_ - read_left_ == prefix_blocks*65536u) {
            if (!prefix_gate.empty()) {
                const auto deadline = std::chrono::steady_clock::now()+std::chrono::seconds(30);
                while (!std::ifstream(prefix_gate).good()) {
                    if (std::chrono::steady_clock::now() >= deadline) return -7;
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }
            }
            if (prefix_fault) return -4;
        }
        if (!wide && size == 512 && cancel_tail_read_result != 512 &&
            request_cancel && request_cancel->load())
            return cancel_tail_read_result;
        last_bulk_size_ = size;
        const std::uint32_t offset = read_total_ - read_left_;
        for (std::size_t i = 0; i < size; ++i)
            data[i] = wide ? calibration_byte(offset + static_cast<std::uint32_t>(i))
                           : image_byte(image_offset(offset + static_cast<std::uint32_t>(i)));
        read_left_ -= static_cast<std::uint32_t>(size);
        last_bulk_completed_ms_ = elapsed_ms;
        if (!wide && request_cancel && read_total_ - read_left_ >= cancel_after_bytes)
            request_cancel->store(true);
        if (wide && request_cancel && cancel_during_calibration) request_cancel->store(true);
        if (read_left_ == 0) {
            available_ = 0;
            status_pending_ = true;
            busy_left_ = 0;
            if (!wide) {
                main_frame_done_ = true;
                scan_finish_ms_ = scan_finish_delay_ms;
                finish_main_scan();
            }
        }
        return static_cast<int>(size);
    }

    void pause_ms(unsigned duration) override
    {
        check(duration >= 1 && duration <= 300, "Unexpected pause length");
        elapsed_ms += duration;
        if (feed_ms_ > 0 && !feed_never_ends) {
            feed_ms_ = feed_ms_ > duration ? feed_ms_ - duration : 0;
            if (feed_ms_ == 0) {
                position += feed_steps_;
                fed_ += static_cast<std::uint32_t>(feed_steps_);
                feed_finished_ = !feed_flag_stuck_low;
            }
        }
        if (scanning_ && ready_ms_ > 0 && !data_never_ready &&
            !(stall_scan_start > 0 && scan_starts == unsigned(stall_scan_start))) {
            ready_ms_ = ready_ms_ > duration ? ready_ms_ - duration : 0;
            if (ready_ms_ == 0) {
                available_ = stage_bytes();
                // Do not put a 431 MB stream into a 26-bit VALIDWORD field.
                // This is readiness only; no SDRAM/backtracking simulation.
                if (regs[0x5a] == 0xc0)
                    available_ = std::min(available_, 8u * 1024u * 1024u);
                feed_finished_ = true;
            }
        }
        if (scan_finish_ms_ > 0)
            scan_finish_ms_ = scan_finish_ms_ > duration ? scan_finish_ms_ - duration : 0;
        for (unsigned tick = 0; tick < duration && kin_active_; ++tick) kinematic_tick();
        if (clearing_) { clearing_ = false; scanning_ = false; }
        if (returning_ms_ > 0 && !no_return_home) {
            if (image_cancelled_ && first_main_bulk_delay_ms)
                std::this_thread::sleep_for(std::chrono::milliseconds(25));
            returning_ms_ = returning_ms_ > duration ? returning_ms_ - duration : 0;
            if (returning_ms_ == 0) { position = -agohome_park_depth; scanning_ = false; }
        }
    }

    /** Image content the path must deliver unchanged. */
    static std::uint8_t image_byte(std::uint32_t offset)
    { return static_cast<std::uint8_t>((offset * 7u + (offset >> 11)) & 0xff); }

private:
    void consume_unacked()
    {
        check(unacked_write_budget > 0,
              "Register write before the previous acknowledgement");
        --unacked_write_budget;
        ++unacked_writes;
        ack_pending_ = false;
    }

    std::uint8_t read_register(std::uint8_t address) const
    {
        if (address == 0x40) return reg40();
        if (address == 0x41)
            return static_cast<std::uint8_t>(home_lost_after_timing_write && timing_written_ ?
                                             reg41() & ~0x08 : reg41());
        if (address >= 0x42 && address <= 0x45)
            return static_cast<std::uint8_t>((available_ / 2 + stale_valid_words) >>
                                             (8 * (0x45 - address)));
        if (address >= 0x48 && address <= 0x4a)
            return static_cast<std::uint8_t>((fed_ & 0x1fffff) >> (8 * (0x4a - address)));
        if (address >= 0x4b && address <= 0x4d)
            return static_cast<std::uint8_t>(lines_ >> (8 * (0x4d - address)));
        if (address == 0x6c) return pin_levels;
        if (address == 0xa6 && vary_a6_input && !(regs[0xa7] & 0x10))
            return static_cast<std::uint8_t>(regs[address] ^ 0x10);
        if (address == 0x39 && bad_main_readback && main_started_)
            return static_cast<std::uint8_t>(regs[address] ^ 1);
        if (address == 0x0d) return 0;
        return regs[address];
    }

    void write_register(std::uint8_t address, std::uint8_t value)
    {
        if (address == 0x06 && value == 0x10) {
            reads_at_timing_write = register_reads;
            timing_written_ = true;
        }
        char text[24];
        std::snprintf(text, sizeof text, "W %02x=%02x", address, value);
        log.push_back(text);
        check(address != 0x0e, "SCANRESET written");
        if (address == 0x0f) {
            check(value == 0x01, "Unknown action value");
            regs_at_move.push_back(regs);
            reads_at_move = register_reads;
            ++moves;
            if (request_cancel && cancel_during_lock && !session_mode_seen_)
                request_cancel->store(true);
            if (active()) hazards.push_back("REG0F while an action is in progress");
            start_action();
            return;
        }
        if (address == 0x0d) {
            if (value & 0x01) lines_ = 0;
            if (value & 0x04) fed_ = 0;
            return;
        }
        // The automatic return is the only motion that host writes may
        // overlap in the observed sequence (scan-enable clear, lamp off).
        if (feed_ms_ > 0 || kin_active_ ||
            (scanning_ && address != 0x01 && returning_ms_ == 0 &&
             !(image_cancelled_ && address == 0x03)))
            hazards.push_back(std::string("register write during motion: ") + text);
        if (main_frame_done_ && (scan_finish_ms_ > 0 || scan_finish_stuck_low) &&
            (address == 0x03 || (address == 0x01 && !(value & 1))))
            hazards.push_back("end-of-scan write before SCANFSH");
        if (address == 0x02 && (value & 0x10)) ++powered_writes;
        if (address == 0x06 && (value & 0x10)) powered_ = true;
        if (address == 0x02 && (value & 0x20)) session_mode_seen_ = true;
        // Re-applying the E1 block (REG06=0xF0; sessions use 0x10) ends the
        // scan-session mode of the model: the next feeds are LockPosition ones.
        if (address == 0x06 && value == 0xf0) {
            session_mode_seen_ = false;
            image_cancelled_ = false;
            if (request_cancel && cancel_during_init) request_cancel->store(true);
        }
        if (address == 0x01) scanfsh_ready_ = true;
        if (address == 0x01 && (regs[0x01] & 1) && !(value & 1) && scanning_ &&
            returning_ms_ == 0) {
            if (image_cancelled_) {
                cancel_clear_ack_pending_ = true;
                available_ = 0;
                scanning_ = false;
                scanfsh_ready_ = false;
                finish_main_scan();
            } else clearing_ = true;
        }
        if (address == 0x01 && !(regs[0x01] & 1) && (value & 1)) feed_finished_ = false;
        if (static_cast<int>(address) == ignore_writes_to) return;
        regs[address] = value;
    }

    void start_action()
    {
        feed_finished_ = false;
        if (regs[0x01] & 0x01) {
            if ((regs[0x04] & 0x40) == 0) {
                image_cancelled_ = false;
                main_started_ = true;
                main_frame_done_ = false;
                scan_finish_ms_ = 0;
                if (absolute_image) set_image_geometry();
            }
            scanning_ = true;
            ready_ms_ = 20;
            ++scan_starts;
            lines_ = static_cast<std::uint32_t>(((regs[0x25] & 0x0f) << 16) | (regs[0x26] << 8) | regs[0x27]);
            if (regs[0x02] & 0x10) {
                // Moving acquisition: four motor steps per line is arbitrary.
                position += static_cast<long>(lines_) * 4;
                fed_ += lines_ * 4;
            }
            log.push_back((regs[0x02] & 0x10) ? "START moving scan" : "START stationary scan");
            return;
        }
        if (!(regs[0x02] & 0x10)) { hazards.push_back("REG0F feed without motor power"); return; }
        if (!session_mode_seen_) { start_kinematic_feed(); return; }
        if (regs[0x02] & 0x04) hazards.push_back("reverse feed requested");
        log.push_back("START feed");
        if (motor_never_starts) return;
        feed_steps_ = ((regs[0x3d] & 0x0f) << 16) | (regs[0x3e] << 8) | regs[0x3f];
        feed_steps_ += 8L * regs[0x6a];
        feed_ms_ = feed_steps_ > 5430 ? 200u + static_cast<unsigned>(feed_steps_ / 13) : 400u;
        if (cancel_during_positioning && request_cancel && regs[0x01] == 0x22)
            request_cancel->store(true);
        if (stall_positioning && regs[0x01] == 0x22) feed_never_ends = true;
    }

    // Reconstruct absolute raw coordinates from the actual staged optical
    // window, last positioning distance, and uploaded slow-curve plateau.
    // This checks host register/geometry consistency, not physical accuracy.
    void set_image_geometry()
    {
        const unsigned period = (unsigned(regs[0x38]) << 8) | regs[0x39];
        const unsigned dpiset = (unsigned(regs[0x2c]) << 8) | regs[0x2d];
        const unsigned start = (unsigned(regs[0x30]) << 8) | regs[0x31];
        const unsigned end = (unsigned(regs[0x32]) << 8) | regs[0x33];
        const unsigned channels = (regs[0x04] & 0x0c) ? 1u : 3u;
        const unsigned optical_start = period == 11000 ? 208 : period == 5500 ? 114 : 67;
        const unsigned full_width = period == 11000 ? 10200 : period == 5500 ? 5100 :
                                    dpiset == 400 ? 850 : dpiset == 600 ? 1276 : 2550;
        const unsigned bright_groups = period == 11000 ? 1 : period == 5500 ? 2 :
                                       dpiset == 400 ? 23 : dpiset == 600 ? 8 : 4;
        check(start >= optical_start && (start-optical_start)*dpiset % 1200 == 0,
              "Main window has the wrong deletion phase");
        const unsigned width = (end-start)*dpiset/1200;
        // Vendor main-window alignment, independently observed in the DLL.
        // Reject unsupported geometry rather than synthesize a valid odd row.
        check(width % 2u == 0, "Odd main sensor width");
        image_stride_ = width * channels;
        image_full_stride_ = full_width * channels;
        image_x_bytes_ = (start-optical_start)*dpiset/1200 * channels;
        check(image_stride_ && image_x_bytes_ + image_stride_ <= image_full_stride_,
              "Main window exceeds full platen");
        const bool cached = regs[0x1f] == 1;
        const long base = (cached ? (channels == 3 ? 3100 : 3148)
                                  : (channels == 3 ? 706 : 754) - 4L*bright_groups) - 4L*regs[0x21];
        check(feed_steps_ >= base, "Main positioning precedes full origin");
        unsigned cap = 0;
        for (auto it = uploads.rbegin(); it != uploads.rend(); ++it)
            if (it->address == kMotorSlotAddresses[0] && it->logical_bytes == kMotorTableBytes) {
                cap = it->bytes[kMotorTableBytes-2] | (unsigned(it->bytes[kMotorTableBytes-1]) << 8);
                break;
            }
        check(cap != 0, "Missing main scan curve");
        const unsigned denominator = period * ((regs[0x1e] & 1u) + 1u);
        // The programmed displacement is floored and may be reduced by one
        // quarter-step to avoid zero FEEDL. Recover the nominal raw row.
        image_y0_ = static_cast<unsigned>(((feed_steps_-base)*cap + denominator-1u)/denominator);
    }

    std::uint32_t image_offset(std::uint32_t offset) const
    {
        if (!absolute_image || (image_stride_ == image_full_stride_ && !image_y0_ && !image_x_bytes_))
            return offset;
        return (offset/image_stride_ + image_y0_)*image_full_stride_ +
               image_x_bytes_ + offset%image_stride_;
    }

    void start_kinematic_feed()
    {
        const bool reverse = (regs[0x02] & 0x04) != 0;
        if (reverse && home()) hazards.push_back("reverse feed from HOME");
        log.push_back(reverse ? "START lock reverse" : "START lock forward");
        ++lock_feeds;
        if (motor_never_starts) return;
        kin_total_ = static_cast<long>(((regs[0x3d] & 0x0f) << 16) |
                                       (regs[0x3e] << 8) | regs[0x3f]) + 8L * regs[0x6a];
        kin_ramp_ = 4L * regs[0x6a];
        kin_table_.clear();
        // Step periods: the latest table uploaded to slot 3 (FAST/HOME).
        for (auto it = uploads.rbegin(); it != uploads.rend(); ++it)
            if (it->address == 0x1000c000u) {
                for (std::size_t i = 0; i + 1 < it->bytes.size(); i += 2)
                    kin_table_.push_back(static_cast<std::uint16_t>(
                        it->bytes[i] | (it->bytes[i + 1] << 8)));
                break;
            }
        kin_done_ = 0;
        kin_direction_ = reverse ? -1 : 1;
        kin_stop_pending_ = false;
        kin_frozen_ = false;
        kin_stop_left_ms_ = 0;
        kin_brake_left_ = 0;
        kin_active_ = true;
        kin_step_left_ms_ = step_period_ms();
    }

    /** Period of the next step: table entry by ramp position (one entry per step). */
    double step_period_ms() const
    {
        if (kin_table_.empty()) return 1.0 / lock_speed;
        const long remaining = kin_total_ - kin_done_;
        long index = kin_ramp_ > 0 ? kin_ramp_ - 1 : 0;
        if (kin_done_ < kin_ramp_) index = kin_done_;
        else if (remaining <= kin_ramp_) index = std::max(0L, remaining - 1);
        index = std::min<long>(index, static_cast<long>(kin_table_.size()) - 1);
        return kin_table_[static_cast<std::size_t>(index)] * kLockTickMs;
    }

    void kinematic_tick()
    {
        if (kin_frozen_) return;                 // stopped, motor flag may stay
        double budget = 1.0;
        while (budget > 0 && kin_active_ && !kin_frozen_) {
            if (kin_step_left_ms_ > budget) { kin_step_left_ms_ -= budget; return; }
            budget -= kin_step_left_ms_;
            step_once();
            kin_step_left_ms_ = step_period_ms();
        }
    }

    void step_once()
    {
        if (kin_stop_pending_) {
            if (kin_done_ >= kin_total_) { finish_stop(); return; }  // count bound
            if (kin_stop_left_ms_ > 0) {
                kin_stop_left_ms_ -= step_period_ms();   // late stop: keep stepping
                move_one();
                return;
            }
            if (kin_brake_left_ > 0) { --kin_brake_left_; move_one(); }
            if (kin_brake_left_ == 0) finish_stop();
            return;
        }
        if (kin_done_ >= kin_total_) {
            if (!feed_never_ends) kin_active_ = false;
            else kin_frozen_ = true;
            return;
        }
        const long remaining = kin_total_ - kin_done_;
        const bool constant = kin_done_ >= kin_ramp_ && remaining > kin_ramp_;
        const long before = position;
        move_one();
        if (kin_done_ >= kin_total_ - kin_ramp_ && !feed_flag_stuck_low)
            feed_finished_ = true;
        const bool crossed = kin_direction_ < 0 && before > 0 && position <= 0;
        if (crossed && home() && (constant || (home_stop_during_acceleration &&
            kin_done_ <= kin_ramp_ && remaining > kin_ramp_)) && !home_stop_broken) {
            kin_stop_pending_ = true;
            kin_stop_left_ms_ = home_stop_delay_ms;
            kin_brake_left_ = static_cast<long>(constant && kin_ramp_ == 1020 ?
                                                recovery_stop_steps : home_stop_steps);
        }
    }

    void finish_stop()
    {
        kin_frozen_ = true;
        if (!incomplete_stop) kin_active_ = false;
    }

    void move_one()
    {
        ++kin_done_;
        position += kin_direction_;
        ++fed_;
        lock_min_position = std::min(lock_min_position, position);
    }

    void finish_main_scan()
    {
        if (regs[0x02] & 0x20) { returning_ms_ = 2500; log.push_back("AUTO return"); }
        else hazards.push_back("main scan finished without AGOHOME");
    }

    std::uint8_t calibration_byte(std::uint32_t offset) const
    {
        // Three little-endian 16-bit lanes per pixel. Black level follows
        // the signed AFE offset code; lit pixels add a gain-scaled level.
        const std::uint32_t start = static_cast<std::uint32_t>((regs[0x30] << 8) | regs[0x31]);
        const std::uint32_t width = static_cast<std::uint32_t>((regs[0x32] << 8) | regs[0x33]) - start;
        const std::uint32_t pixel = (offset / 6) % width;
        const unsigned lane = (offset % 6) / 2;
        const std::uint16_t code = afe[5 + lane];
        const long signed_code = (code & 0x100) ? -long(code & 0xff) : long(code);
        const bool flat = flat_black_from_read > 0 && ahb_reads >= unsigned(flat_black_from_read);
        long level = calibration_black_base[lane] + (flat ? 0 : 100 * signed_code);
        // Optical black is a fixed sensor region, not a window offset.
        // The synthetic shielded region must contain the configured
        // OPTICALBLACK windows (5..14, 8..27 and 16..55 respectively).
        // Do not inadvertently count lit pixels as black at Speed2.
        const unsigned period = (unsigned(regs[0x38]) << 8) | regs[0x39];
        const unsigned black_pixels = regs[0x5a] == 0xc0 ? 80 : period == 5500 ? 40 : 20;
        if ((regs[0x03] & 0x10) && start + pixel >= 0x14 + black_pixels)
            level += calibration_white[lane] * 63 * 6 / (63 + 5 * (63 - long(afe[2 + lane] & 0x3f)));
        level = std::max(0L, std::min(65535L, level));
        return static_cast<std::uint8_t>((offset & 1) ? level >> 8 : level);
    }

    bool ack_pending_ = false;
    bool cancel_core_pending_ = false;
    bool cancel_clear_ack_pending_ = false;
    unsigned long last_bulk_completed_ms_ = 0;
    unsigned long cancel_clear_ack_ms_ = 0;
    bool image_cancelled_ = false;
    bool gamma_cleanup_ = false;
    std::size_t last_bulk_size_ = 0;
    bool fail_next_bulk_in_ = false;
    bool timing_written_ = false;
    bool status_pending_ = false;
    unsigned busy_left_ = 0;
    std::uint32_t pending_upload_ = 0;
    std::uint32_t pending_address_ = 0;
    std::uint32_t read_left_ = 0;
    std::uint32_t read_total_ = 0;
    std::uint32_t available_ = 0;
    unsigned feed_ms_ = 0;
    long feed_steps_ = 0;
    unsigned image_stride_ = 0, image_full_stride_ = 0, image_x_bytes_ = 0, image_y0_ = 0;
    bool feed_finished_ = false;
    bool scanning_ = false;
    bool main_started_ = false;
    bool main_frame_done_ = false;
    unsigned scan_finish_ms_ = 0;
    bool clearing_ = false;
    unsigned ready_ms_ = 0;
    unsigned returning_ms_ = 0;
    std::uint32_t fed_ = 0;
    std::uint32_t lines_ = 0;
    bool override_used_ = false;
    bool powered_ = true;        ///< REG41.PWRBIT (cold: 0 until REG06 bit 4).
    bool session_mode_seen_ = false; ///< REG02 had AGOHOME: scan session.
    bool scanfsh_ready_ = true;  ///< REG41.SCANFSH (cold: 0 until REG01 write).
    bool kin_active_ = false;
    bool kin_stop_pending_ = false;
    bool kin_frozen_ = false;
    double kin_stop_left_ms_ = 0;
    long kin_brake_left_ = 0;
    int kin_direction_ = 1;
    long kin_total_ = 0;
    long kin_ramp_ = 0;
    long kin_done_ = 0;
    double kin_step_left_ms_ = 0;
    std::vector<std::uint16_t> kin_table_;
};

} // namespace gl845sim

#endif // OPTICBOOK4800_TESTS_GL845_SCAN_SIM_H
