// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Offline-only motor-curve bytes for arithmetic regression tests.
 */
#include "../../sane/backend/opticbook4800/opticbook4800_motor_tables.h"
#include <cstdio>
#include <cstdlib>
#include <string>

int main(int argc, char** argv)
{
    using namespace opticbook4800;
    if (argc != 2) return 2;
    std::string which = argv[1];
    MotorCurveKind kind;
    std::uint16_t cap = 437;
    if (which == "lock") kind = MotorCurveKind::LOCK;
    else if (which == "return") kind = MotorCurveKind::RETURN;
    else if (which == "slow437") kind = MotorCurveKind::SLOW;
    else if (which == "slow1750") { kind = MotorCurveKind::SLOW; cap = 1750; }
    else if (which == "slow2625") { kind = MotorCurveKind::SLOW; cap = 2625; }
    else if (which == "slow5500") { kind = MotorCurveKind::SLOW; cap = 5500; }
    else if (which == "slow11000") { kind = MotorCurveKind::SLOW; cap = 11000; }
    else return 2;
    auto bytes = motor_curve_bytes(motor_curve(kind, cap));
    return std::fwrite(bytes.data(), 1, bytes.size(), stdout) == bytes.size() ? 0 : 1;
}
