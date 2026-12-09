// SPDX-License-Identifier: GPL-2.0-or-later

/** @file @brief Direct negative and ordering tests of the SCAN-clear controller. */
#include "opticbook4800_calibration_control.h"
#include <cstdint>
#include <iostream>
#include <stdexcept>

using namespace opticbook4800;

namespace {
void require(bool ok, const char* message)
{
    if (!ok) throw std::runtime_error(message);
}

// Borrowed capability, not a second USB implementation. The actual framing,
// marker handling and stage allowlist are tested through BoundedScanUsbPort.
struct FakePort final : CalibrationScanClearPort {
    std::uint8_t reg01 = 0x03;
    unsigned reads = 0, writes = 0;
    unsigned fail_read = 0;
    bool fail_write = false;
    bool ignore_write = false;

    bool read_reg01(std::uint8_t& value) override
    {
        ++reads;
        if (reads == fail_read) return false;
        value = reg01;
        return true;
    }
    bool write_reg01(std::uint8_t value) override
    {
        ++writes;
        require(value == 0x02 || value == 0x22, "Unexpected SCAN-clear value");
        if (fail_write) return false;
        if (!ignore_write) reg01 = value;
        return true;
    }
};
}

int main()
{
    try {
        {
            FakePort port;
            CalibrationScanClear preliminary(port, CalibrationScanClearMode::PRELIMINARY);
            CalibrationScanClear shading(port);
            for (unsigned i = 0; i < 5; ++i) {
                require(preliminary.clear_preliminary(i) && port.reg01 == 0x02,
                        "Preliminary clear failed");
                port.reg01 = 0x03; // The next independent scan action.
            }
            require(preliminary.phase() == CalibrationScanClearPhase::COMPLETE &&
                    !preliminary.clear_preliminary(4) && port.writes == 5,
                    "Repeated completed preliminary clear");
            require(shading.clear_dark() && port.reg01 == 0x02 &&
                    shading.phase() == CalibrationScanClearPhase::NEED_BRIGHT_CLEAR,
                    "Dark clear failed");
            port.reg01 = 0x23;
            require(shading.clear_bright() && port.reg01 == 0x22 &&
                    shading.phase() == CalibrationScanClearPhase::COMPLETE &&
                    port.writes == 7 && port.reads == 14,
                    "Bright clear failed");
            require(!shading.clear_bright() && port.writes == 7, "Repeated bright clear");
        }
        for (unsigned fault = 0; fault < 5; ++fault) {
            FakePort port;
            // Wrong precondition, failed initial read, ambiguous write,
            // failed acknowledgement read, or readback with unchanged SCAN.
            if (fault == 0) port.reg01 = 0x23;
            if (fault == 1) port.fail_read = 1;
            if (fault == 2) port.fail_write = true;
            if (fault == 3) port.fail_read = 2;
            if (fault == 4) port.ignore_write = true;
            CalibrationScanClear shading(port);
            const unsigned expected_writes = fault < 2 ? 0 : 1;
            require(!shading.clear_dark() &&
                    shading.phase() == CalibrationScanClearPhase::FAILED &&
                    shading.write_attempted() == (expected_writes != 0) &&
                    port.writes == expected_writes, "Fault accepted");
            const unsigned reads = port.reads;
            require(!shading.clear_dark() && port.writes == expected_writes &&
                    port.reads == reads, "Failure was retried");
        }
        {
            FakePort port;
            CalibrationScanClear shading(port);
            require(!shading.clear_bright() && port.writes == 0 && port.reads == 0,
                    "Bright clear allowed first");
        }
        {
            FakePort port;
            port.fail_write = true;
            CalibrationScanClear preliminary(port, CalibrationScanClearMode::PRELIMINARY);
            require(!preliminary.clear_preliminary(0) && port.writes == 1 &&
                    !preliminary.clear_preliminary(0) && port.writes == 1,
                    "Ambiguous preliminary clear retried");
        }
        std::cout << "OPTICBOOK4800_SCAN_CLEAR_OK\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
