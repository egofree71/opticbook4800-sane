// SPDX-License-Identifier: GPL-2.0-or-later

/** @file @brief Single-pass seven-action RGB calibration integration tests. */
#include "opticbook4800_calibration.h"
#include "opticbook4800_scan_session_reference.h"
#include "../../sane/backend/opticbook4800/opticbook4800_e1_profile.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <vector>

using namespace opticbook4800;
namespace {
void require(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

struct Fake final : CalibrationActions, CalibrationStartPort,
                    CalibrationUsbPort, ShadingUsbPort,
                    CalibrationScanClearPort {
    std::array<std::uint8_t, 256> regs{};
    std::vector<char> sequence;
    unsigned active = 0;
    unsigned triggers = 0;
    unsigned lines_done = 0;
    unsigned shading_uploads = 0;
    unsigned headers = 0;
    unsigned offset = 0;
    unsigned fail_prepare = 0;
    unsigned fail_finish = 0;
    unsigned bad_clear_before = 0;
    unsigned bad_clear_after = 0;
    unsigned fail_upload_bulk = 0;
    unsigned fail_upload_status = 0;
    unsigned fail_start = 0;
    unsigned fail_bulk = 0;
    unsigned bad_geometry = 0;
    unsigned alternate_window = 0;
    unsigned equivalent_scaled_window = 0;
    unsigned fail_preliminary_clear = 0;
    unsigned scan_clears = 0;
    unsigned scan_enables = 0;
    unsigned fail_scan_enable = 0;
    unsigned ignore_scan_enable = 0;
    unsigned bad_reg02 = 0;
    unsigned fail_upload = 0;
    unsigned fail_read = 0;
    bool geometry_left_unchanged = false;
    bool initial_e1_geometry = false;
    std::size_t total_bytes = 0;
    std::uint16_t value = 0;

    void setup(unsigned width, unsigned lines, std::uint8_t reg01,
               std::uint8_t reg02, std::uint8_t reg03)
    {
        regs[0x01] = reg01;
        regs[0x02] = reg02;
        regs[0x03] = reg03;
        regs[0x04] = 0x62;
        regs[0x05] = 0x40;
        if (initial_e1_geometry && active == 1) {
            // Test against the maintained E1 profile, not a second fixture.
            // If that profile changes, the captured stage-zero gate must be
            // reviewed and this comparison should fail.
            for (auto address : {0x25, 0x26, 0x27, 0x2c, 0x2d,
                                 0x30, 0x31, 0x32, 0x33}) {
                bool found = false;
                for (const auto& pair : kE1RegisterProfile)
                    if (pair.address == address) {
                        regs[address] = pair.value;
                        found = true;
                        break;
                    }
                require(found, "E1 profile geometry register missing");
            }
        } else if (!geometry_left_unchanged || active == 1) {
            regs[0x25] = 0;
            regs[0x26] = static_cast<std::uint8_t>(lines >> 8);
            regs[0x27] = static_cast<std::uint8_t>(lines);
            regs[0x2c] = 0x04;
            regs[0x2d] = 0xb0; // Observed DPISET=1200.
            const unsigned first = lines == 1 ? 0x0014 : 0x0338;
            const unsigned last = first + width;
            regs[0x30] = static_cast<std::uint8_t>(first >> 8);
            regs[0x31] = static_cast<std::uint8_t>(first);
            regs[0x32] = static_cast<std::uint8_t>(last >> 8);
            regs[0x33] = static_cast<std::uint8_t>(last);
        }
        if (equivalent_scaled_window == active) {
            // Same derived raw width, different actual DPISET/window.
            regs[0x2c] = 0x01;
            regs[0x2d] = 0x90;
            regs[0x30] = 0;
            regs[0x31] = 0;
            regs[0x32] = static_cast<std::uint8_t>((width * 3) >> 8);
            regs[0x33] = static_cast<std::uint8_t>(width * 3);
        }
        if (alternate_window == active) {
            // Equivalent width with wrong sensor start is not the captured stage.
            ++regs[0x31];
            ++regs[0x33];
        }
        if (bad_geometry == active) ++regs[0x33];
        if (bad_reg02 == active) ++regs[0x02];
        offset = 0;
        total_bytes = std::size_t(width) * lines * 6;
    }
    bool prepare_preliminary(unsigned step, std::uint32_t width) override {
        require(step + 1 == active + 1 &&
                width == preliminary_width(ScanProfile::CAPTURED_CROP, step),
                "Unexpected preliminary order");
        active = step + 1;
        sequence.push_back('P');
        setup(width, 1, 0x02, 0x00, 0x10);
        value = 1000;
        return active != fail_prepare;
    }
    bool finish_preliminary(unsigned step, const std::vector<std::uint8_t>& raw) override {
        require(step + 1 == active && raw.size() == total_bytes &&
                offset == total_bytes, "Incorrect AFE feedback input");
        ++lines_done;
        sequence.push_back('F');
        for (std::size_t i = 0; i < raw.size(); ++i)
            require(raw[i] == (i % 2 ? std::uint8_t(value >> 8) : std::uint8_t(value)),
                    "Incomplete or modified preliminary sample");
        return active != fail_finish;
    }
    bool prepare_dark(std::uint32_t width) override {
        require(active == 5 && shading_uploads == 0 && width == 1342,
                "Dark started before the five preliminary stages");
        active = 6;
        sequence.push_back('D');
        setup(width, 32, 0x02, 0x00, 0x00);
        value = 1024;
        return active != fail_prepare;
    }
    bool prepare_bright(std::uint32_t width) override {
        require(active == 6 && shading_uploads == 1 && width == 1342,
                "Bright started before the dark upload");
        active = 7;
        sequence.push_back('B');
        setup(width, 48, 0x22, 0x10, 0x10);
        value = 40000;
        return active != fail_prepare;
    }
    bool read_register(std::uint8_t address, std::uint8_t& result) override {
        if (active == fail_read && address == 0x25) return false;
        result = regs[address];
        return true;
    }
    bool write_reg0f_one() override {
        sequence.push_back('T');
        ++triggers;
        return active != fail_start;
    }
    int send_calibration_read(const std::uint8_t* desc, unsigned n,
                              unsigned ms) override {
        sequence.push_back('H');
        std::size_t length = std::size_t(desc[4]) | std::size_t(desc[5]) << 8 |
                             std::size_t(desc[6]) << 16 | std::size_t(desc[7]) << 24;
        require(n == 8 && ms == 2000 && length == total_bytes,
                "Wrong AHB data length");
        ++headers;
        return 8;
    }
    ChunkRead receive_calibration(std::uint8_t* out, std::size_t capacity,
                                  unsigned ms) override {
        if (active == fail_bulk) return {ChunkStatus::FAILED, 0};
        require(ms == 2000 && offset < total_bytes, "Unexpected bulk read");
        const auto n = std::min({capacity, std::size_t(4096), total_bytes - offset});
        for (std::size_t i = 0; i < n; ++i)
            out[i] = (offset + i) % 2 == 0 ? static_cast<std::uint8_t>(value)
                                         : static_cast<std::uint8_t>(value >> 8);
        offset += static_cast<unsigned>(n);
        return {ChunkStatus::OK, n};
    }
    bool read_reg01(std::uint8_t& result) override {
        result = regs[0x01];
        if (active == bad_clear_before && scan_clears == active - 1) result = 0;
        if (active == bad_clear_after && scan_clears == active) result = 0;
        return true;
    }
    bool write_reg01(std::uint8_t value_in) override {
        if (value_in & 1) {
            require(active >= 1 && active <= 7 && offset == 0 &&
                    value_in == (active == 7 ? 0x23 : 0x03) &&
                    regs[0x01] == (active == 7 ? 0x22 : 0x02),
                    "SCAN enabled with incorrect pre-start state");
            sequence.push_back('E');
            ++scan_enables;
            if (active == fail_scan_enable) return false;
            if (active != ignore_scan_enable) regs[0x01] = value_in;
            return true;
        }
        require(active >= 1 && offset == total_bytes &&
                value_in == (active == 7 ? 0x22 : 0x02) &&
                regs[0x01] == (active == 7 ? 0x23 : 0x03),
                "SCAN cleared before complete calibration frame");
        sequence.push_back('C');
        ++scan_clears;
        if (active == fail_preliminary_clear) return false;
        regs[0x01] = value_in;
        return true;
    }
    int send_shading_header(const std::uint8_t* header, unsigned n,
                            unsigned ms) override {
        require(n == 8 && ms == 2000 && header[0] == 0x00 &&
                header[1] == 0x40 && header[2] == 0x01 && header[3] == 0x10,
                "Wrong shading AHB address");
        sequence.push_back('U');
        return fail_upload == active ? -1 : 8;
    }
    int send_shading_bulk(const std::uint8_t* bytes, std::size_t n,
                          unsigned ms) override {
        require(n == 16384 && ms == 2000, "Unexpected shading bulk length");
        require(bytes[0] == 0 && bytes[1] == 4 &&
                (active == 6 ? (bytes[2] == 0 && bytes[3] == 0x20) : bytes[3] != 0x20),
                "Shading payload not reconstructed from samples");
        return active == fail_upload_bulk ? -1 : static_cast<int>(n);
    }
    bool read_upload_status(std::uint8_t& result) override {
        if (active == fail_upload_status) return false;
        result = 0x02;
        ++shading_uploads;
        return true;
    }
    void pause_ms(unsigned) override {}
};

void success_and_reuse()
{
    Fake fake;
    Calibration workflow(fake, fake, fake, fake, fake);
    require(workflow.run() &&
            workflow.phase() == CalibrationPhase::COMPLETE &&
            workflow.completed_starts() == 7 && fake.triggers == 7 &&
            fake.headers == 7 && fake.lines_done == 5 &&
            fake.shading_uploads == 2 && fake.scan_clears == 7 &&
            fake.scan_enables == 7 &&
            !workflow.requires_external_recovery(),
            "One-session calibration workflow did not complete");
    require(!workflow.run() && fake.triggers == 7,
            "Completed workflow started a second acquisition");
    for (std::size_t i = 0; i < fake.sequence.size(); ++i)
        if (fake.sequence[i] == 'T')
            require(i > 0 && fake.sequence[i - 1] == 'E',
                    "REG0F was not preceded by checked REG01 SCAN-enable");
}

void fail_closed()
{
    for (unsigned stage : {1u, 3u, 6u, 7u}) {
        Fake fake;
        fake.fail_start = stage;
        Calibration workflow(fake, fake, fake, fake, fake);
        require(!workflow.run() && fake.triggers == stage &&
                workflow.phase() == CalibrationPhase::FAILED &&
                workflow.requires_external_recovery() &&
                !workflow.run() && fake.triggers == stage,
                "Failed REG0F action was retried or continued");
    }
    for (unsigned stage : {1u, 4u, 7u}) {
        Fake fake;
        fake.bad_geometry = stage;
        Calibration workflow(fake, fake, fake, fake, fake);
        require(!workflow.run() && fake.triggers == stage - 1 &&
                workflow.requires_external_recovery(),
                "Wrong horizontal geometry reached REG0F");
    }
    Fake bad;
    bad.bad_reg02 = 7;
    Calibration bad_start(bad, bad, bad, bad, bad);
    require(!bad_start.run() && bad.triggers == 6 &&
            bad.shading_uploads == 1,
            "Bright motor-power configuration reached REG0F");

    Fake other_window;
    other_window.alternate_window = 3;
    Calibration wrong_window(other_window, other_window,
                                         other_window, other_window,
                                         other_window);
    require(!wrong_window.run() && other_window.triggers == 2,
            "Different capture geometry reached REG0F");

    Fake wrong_dpiset;
    wrong_dpiset.equivalent_scaled_window = 4;
    Calibration noncaptured_dpiset(wrong_dpiset, wrong_dpiset,
        wrong_dpiset, wrong_dpiset, wrong_dpiset);
    require(!noncaptured_dpiset.run() && wrong_dpiset.triggers == 3,
            "Arithmetically equivalent but uncaptured DPISET reached REG0F");

    // The calibration start never writes geometry: the bounded port installs
    // each stage window. The cold E1 window is refused before any REG0F.
    Fake initial_e1;
    initial_e1.initial_e1_geometry = true;
    Calibration blocked(initial_e1, initial_e1, initial_e1, initial_e1, initial_e1);
    require(!blocked.run() && initial_e1.triggers == 0 &&
            initial_e1.shading_uploads == 0 && blocked.requires_external_recovery() &&
            !blocked.run() && initial_e1.triggers == 0,
            "E1 geometry was repaired or allowed to trigger");

    // A stage whose window was not installed (here: the wide third line keeps
    // the narrow window) stops before its REG0F; nothing is repaired.
    Fake missing_geometry;
    missing_geometry.geometry_left_unchanged = true;
    Calibration stages(missing_geometry, missing_geometry, missing_geometry,
                       missing_geometry, missing_geometry);
    require(!stages.run() && missing_geometry.triggers == 2 &&
            stages.requires_external_recovery() && !stages.run(),
            "A stage window not installed by the owner reached REG0F");

    // Failed or unlatched REG01 enable must never reach REG0F or retry.
    for (unsigned stage : {1u, 4u, 7u}) {
        Fake refused;
        refused.fail_scan_enable = stage;
        Calibration run(refused, refused, refused, refused, refused);
        require(!run.run() && refused.scan_enables == stage &&
                refused.triggers == stage - 1 &&
                run.requires_external_recovery() && !run.run(),
                "Uncertain scan-enable write continued to REG0F");
        Fake ignored;
        ignored.ignore_scan_enable = stage;
        Calibration unread(ignored, ignored, ignored, ignored, ignored);
        require(!unread.run() && ignored.triggers == stage - 1 &&
                unread.requires_external_recovery(),
                "SCAN enable without matching readback reached REG0F");
    }

    Fake bad_clear;
    bad_clear.fail_preliminary_clear = 2;
    Calibration failed_clear(bad_clear, bad_clear, bad_clear,
                                        bad_clear, bad_clear);
    require(!failed_clear.run() && bad_clear.triggers == 2 &&
            bad_clear.lines_done == 1 && bad_clear.scan_clears == 2 &&
            failed_clear.requires_external_recovery() &&
            !failed_clear.run() && bad_clear.triggers == 2,
            "Uncertain preliminary clear did not stop later acquisition");

    Fake missing;
    missing.fail_read = 1;
    Calibration missing_register(missing, missing, missing,
                                            missing, missing);
    require(!missing_register.run() && missing.triggers == 0 &&
            missing_register.requires_external_recovery(),
            "Missing register read reached REG0F");

    Fake wrong_order;
    CalibrationStart ordered(wrong_order);
    require(!ordered.start(1) && ordered.failed() &&
            !ordered.start(0) && wrong_order.triggers == 0,
            "Out-of-order REG0F request permitted or retried");

    Fake no_data;
    no_data.fail_bulk = 3;
    Calibration truncated(no_data, no_data, no_data, no_data, no_data);
    require(!truncated.run() && no_data.triggers == 3 &&
            no_data.shading_uploads == 0 && truncated.requires_external_recovery(),
            "Failed preliminary data continued to shading");

    Fake no_upload;
    no_upload.fail_upload = 6;
    Calibration failed_upload(no_upload, no_upload, no_upload,
                                         no_upload, no_upload);
    require(!failed_upload.run() && no_upload.triggers == 6 &&
            no_upload.shading_uploads == 0,
            "Failed dark upload started bright acquisition");

}


void every_calibration_boundary()
{
    // Test the actual complete sequence rather than the retired nested
    // sequence/one-line callback stubs. No subsequent action on failure.
    for (unsigned stage : {1u, 3u, 6u, 7u}) {
        for (int fault = 0; fault < (stage >= 6 ? 7 : 4); ++fault) {
            Fake fake;
            if (fault == 0) fake.fail_prepare = stage;
            if (fault == 1) fake.fail_bulk = stage;
            if (fault == 2) fake.bad_clear_before = stage;
            if (fault == 3) fake.bad_clear_after = stage;
            if (fault == 4) fake.fail_upload = stage;
            if (fault == 5) fake.fail_upload_bulk = stage;
            if (fault == 6) fake.fail_upload_status = stage;
            Calibration calibration(fake, fake, fake, fake, fake);
            require(!calibration.run() && calibration.requires_external_recovery() &&
                    calibration.phase() == CalibrationPhase::FAILED &&
                    calibration.failed_at() != CalibrationPhase::NEW &&
                    fake.active == stage && fake.triggers <= stage &&
                    fake.shading_uploads == (stage == 7 ? 1u : 0u),
                    "Calibration boundary did not fail closed");
            const auto triggers = fake.triggers;
            require(!calibration.run() && fake.triggers == triggers,
                    "Calibration failure was retried");
        }
    }
    Fake finish;
    finish.fail_finish = 3;
    Calibration bad_finish(finish, finish, finish, finish, finish);
    require(!bad_finish.run() && finish.triggers == 3 && finish.scan_clears == 3 &&
            bad_finish.preliminary_step() == 3, "Failed AFE decision continued");
}

} // namespace

int main()
{
    try {
        success_and_reuse();
        fail_closed();
        every_calibration_boundary();
        std::cout << "OPTICBOOK4800_CALIBRATION_WORKFLOW_OK\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
