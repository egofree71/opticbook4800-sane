// SPDX-License-Identifier: GPL-2.0-or-later

#ifndef OPTICBOOK4800_USB_DIAG_CORE_H
#define OPTICBOOK4800_USB_DIAG_CORE_H

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include "../sane/backend/opticbook4800/opticbook4800_e1_core.h"

namespace opticbook4800_usb_diag {

// Observed (USB descriptor): exact model identity. Keep the passive
// diagnostic's fixed allowlist independent of the scan transport.
constexpr std::uint16_t kVendorId = 0x07b3;
constexpr std::uint16_t kProductId = 0x1301;
// Software policy: one bounded read per allowlisted request, in ms.
constexpr unsigned int kTransferTimeoutMs = 500;
// Software policy: fixed four-entry V0 read-only allowlist (HARDWARE.md).
constexpr std::size_t kProbeCount = 4;
// The existing E1 admission snapshot, not a caller-selected register range.
constexpr std::size_t kSnapshotCount = opticbook4800::e1core::kBaselineRegisters.size();
constexpr std::size_t kTotalProbeCount = kProbeCount + kSnapshotCount;

/**
 * @brief An immutable, captured vendor control-IN request descriptor.
 *
 * Entries come from the proposed V0 allowlist in docs/HARDWARE.md or
 * the fixed standard E1 baseline. Length is in bytes.
 * No request permits an OUT data stage.
 */
struct ProbeSpec {
    const char* name;
    std::uint8_t request_type;
    std::uint8_t request;
    std::uint16_t value;
    std::uint16_t index;
    std::uint8_t length;
    bool requires_marker;
};

/** @brief Returns exactly four fixed, read-only requests; never caller input. */
const std::array<ProbeSpec, kProbeCount>& probe_allowlist() noexcept;
/** Indexed V0 or baseline read; out-of-range indices throw. */
ProbeSpec probe_spec(std::size_t index);

/**
 * @brief Result of one USB control-IN transaction or synthetic equivalent.
 *
 * A negative transferred value denotes a transport error. Nonnegative values
 * denote the actual number of received bytes, not the requested length.
 * Only the first two bytes can be relevant to the V0 allowlist.
 */
struct TransferResult {
    int transferred = -1;
    std::array<std::uint8_t, 2> data{{0, 0}};

    TransferResult() = default;
    TransferResult(int length, std::uint8_t first, std::uint8_t second)
        : transferred(length), data{{first, second}} {}
};

/**
 * @brief The only transport capability exposed to the probe runner.
 *
 * The index selects exactly one entry from probe_spec(); an invalid
 * index must fail. This interface provides no write, reset, interface
 * claim, or motor operation.
 */
class ReadOnlyTransport {
public:
    virtual ~ReadOnlyTransport() = default;
    virtual TransferResult read(std::size_t probe_index) = 0;
};

struct ProbeValue {
    bool valid = false;
    std::uint8_t byte = 0;
};

/**
 * @brief Fail-closed result containing only individually validated bytes.
 *
 * Invalid or missing replies are never converted into zero-valued status.
 * Successful REG41 bits are raw controller reports, not HOME validation.
 */
struct ProbeReport {
    bool complete = false;
    std::array<ProbeValue, kTotalProbeCount> values{};
    std::string error;
};

/** @brief Limits a probe to REG41, all four V0 reads, or the E1 baseline. */
enum class ProbeScope {
    FirstStatusOnly,
    FullAllowlist,
    BaselineSnapshot,
};

/**
 * @brief Executes the selected allowlisted reads at most once, in fixed order.
 *
 * The first-status scope issues only REG41; the snapshot scope issues only
 * the fixed E1 baseline. A complete report means every
 * requested read passed framing validation; values not requested stay invalid.
 * Stops on any transport or framing error; never retries or grants motor use.
 */
ProbeReport run_probe(ReadOnlyTransport& transport,
                      ProbeScope scope = ProbeScope::FullAllowlist);

} // namespace opticbook4800_usb_diag

#endif // OPTICBOOK4800_USB_DIAG_CORE_H
