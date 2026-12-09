// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Deterministic offline tests for the four-request USB diagnostic.
 *
 * Synthetic responses only; no USB headers, library, or device access.
 */

#include "../../tools/opticbook4800_usb_diag_core.h"

#include <cassert>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace diag = opticbook4800_usb_diag;

class FakeTransport final : public diag::ReadOnlyTransport {
public:
    std::vector<diag::TransferResult> responses;
    std::size_t calls = 0;

    diag::TransferResult read(std::size_t probe_index) override
    {
        const auto& spec = diag::probe_allowlist()[probe_index];
        assert(calls < diag::kProbeCount);
        assert(probe_index == calls);
        assert(spec.request_type == 0xc0);
        assert(spec.value == 0x008e);
        assert(spec.length == (calls == 3 ? 1 : 2));
        const auto response = responses.at(calls);
        ++calls;
        return response;
    }
};

static std::vector<diag::TransferResult> valid_responses()
{
    // Synthetic values; none claims to reproduce a cold-start measurement.
    return {{2, 0x00, 0x55}, {2, 0xf0, 0x55},
            {2, 0x10, 0x55}, {1, 0x00, 0x00}};
}

static void verify_allowlist()
{
    const auto& a = diag::probe_allowlist();
    assert(a.size() == 4);
    assert(a[0].index == 0x4122 && a[0].request == 0x04);
    assert(a[1].index == 0x4022 && a[1].request == 0x04);
    assert(a[2].index == 0x0622 && a[2].request == 0x04);
    assert(a[3].index == 0x0000 && a[3].request == 0x0c);
    assert(a[0].requires_marker && a[1].requires_marker &&
           a[2].requires_marker && !a[3].requires_marker);
    assert(diag::kVendorId == 0x07b3 && diag::kProductId == 0x1301);
    assert(diag::kTransferTimeoutMs > 0 && diag::kTransferTimeoutMs <= 1000);
}

static void verify_success()
{
    FakeTransport transport;
    transport.responses = valid_responses();
    const auto report = diag::run_probe(transport);
    assert(report.complete && report.error.empty() && transport.calls == 4);
    for (std::size_t i = 0; i < 4; ++i)
        assert(report.values[i].valid);
    assert(report.values[0].byte == 0);
    assert(report.values[3].byte == 0);
}

static void verify_first_status_only()
{
    FakeTransport transport;
    transport.responses = valid_responses();
    const auto report = diag::run_probe(transport, diag::ProbeScope::FirstStatusOnly);
    assert(report.complete && report.error.empty() && transport.calls == 1);
    assert(report.values[0].valid);
    for (std::size_t i = 1; i < diag::kProbeCount; ++i)
        assert(!report.values[i].valid);

    // A malformed REG41 must abort without attempting any other read.
    for (const auto malformed : {
        diag::TransferResult{-7, 0, 0},
        diag::TransferResult{1, 0, 0x55},
        diag::TransferResult{2, 0, 0},
    }) {
        FakeTransport failed;
        failed.responses = valid_responses();
        failed.responses[0] = malformed;
        const auto error = diag::run_probe(failed, diag::ProbeScope::FirstStatusOnly);
        assert(!error.complete && !error.values[0].valid);
        assert(!error.error.empty() && failed.calls == 1);
    }
}

static void verify_failure(std::size_t index, diag::TransferResult replacement)
{
    FakeTransport transport;
    transport.responses = valid_responses();
    transport.responses[index] = replacement;
    const auto report = diag::run_probe(transport);
    assert(!report.complete && !report.error.empty());
    assert(transport.calls == index + 1); // stop immediately, no retry
    for (std::size_t i = 0; i < 4; ++i)
        assert(report.values[i].valid == (i < index));
}

int main()
{
    verify_allowlist();
    verify_success();
    verify_first_status_only();
    for (std::size_t i = 0; i < 4; ++i) {
        verify_failure(i, {-7, 0x00, 0x00}); // synthetic USB timeout
        verify_failure(i, {0, 0x00, 0x00});  // no response
        verify_failure(i, {3, 0x01, 0x55}); // overlength
    }
    for (std::size_t i = 0; i < 3; ++i) {
        verify_failure(i, {1, 0x00, 0x55}); // truncated ASIC reply
        verify_failure(i, {2, 0x00, 0x00}); // bad ASIC marker
    }
    verify_failure(3, {2, 0x00, 0x55}); // overlong USB-core reply
}
