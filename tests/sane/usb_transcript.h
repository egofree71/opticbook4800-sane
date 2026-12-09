// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Test-only transport wrapper that fingerprints every USB call.
 *
 * Wraps another ScanUsbTransactions (the synthetic GL845) and folds
 * each call into an FNV-1a hash: the kind of call, all its parameters
 * (request type, request, value, index, length, timeout, endpoint, pause
 * length), the bytes sent, the returned status and the bytes received.
 * Two acquisitions with the same hash issued the same requests, in the same
 * order, with the same pauses, and saw the same answers. Never used with a
 * real scanner.
 */

#ifndef TESTS_SANE_USB_TRANSCRIPT_H
#define TESTS_SANE_USB_TRANSCRIPT_H

#include <cstddef>
#include <cstdint>

namespace opticbook4800_test {

template <class Transactions>
class UsbTranscript final : public Transactions {
public:
    explicit UsbTranscript(Transactions& inner) : inner_(inner) {}

    void reset() { hash_ = kOffset; calls_ = 0; }
    std::uint64_t hash() const { return hash_; }
    std::size_t calls() const { return calls_; }

    int control_in(std::uint8_t type, std::uint8_t request, std::uint16_t value,
                   std::uint16_t index, std::uint8_t* data, unsigned length,
                   unsigned timeout_ms) override
    {
        const int result = inner_.control_in(type, request, value, index, data, length,
                                             timeout_ms);
        header('I', type, request, value, index, length, timeout_ms, result);
        if (result > 0) bytes(data, static_cast<std::size_t>(result));
        return result;
    }
    int control_out(std::uint8_t type, std::uint8_t request, std::uint16_t value,
                    std::uint16_t index, const std::uint8_t* data, unsigned length,
                    unsigned timeout_ms) override
    {
        const int result = inner_.control_out(type, request, value, index, data, length,
                                              timeout_ms);
        header('O', type, request, value, index, length, timeout_ms, result);
        bytes(data, length);
        return result;
    }
    int bulk_in(std::uint8_t endpoint, std::uint8_t* data, std::size_t length,
                unsigned timeout_ms) override
    {
        const int result = inner_.bulk_in(endpoint, data, length, timeout_ms);
        header('i', endpoint, 0, 0, 0, length, timeout_ms, result);
        if (result > 0) bytes(data, static_cast<std::size_t>(result));
        return result;
    }
    int bulk_out(std::uint8_t endpoint, const std::uint8_t* data, std::size_t length,
                 unsigned timeout_ms) override
    {
        const int result = inner_.bulk_out(endpoint, data, length, timeout_ms);
        header('o', endpoint, 0, 0, 0, length, timeout_ms, result);
        bytes(data, length);
        return result;
    }
    void pause_ms(unsigned duration_ms) override
    {
        inner_.pause_ms(duration_ms);
        header('P', 0, 0, 0, 0, 0, duration_ms, 0);
    }

private:
    static constexpr std::uint64_t kOffset = 1469598103934665603ull;
    void mix(std::uint64_t value, unsigned octets)
    {
        for (unsigned i = 0; i < octets; ++i)
            hash_ = (hash_ ^ ((value >> (8 * i)) & 0xff)) * 1099511628211ull;
    }
    void header(char kind, unsigned a, unsigned b, unsigned c, unsigned d,
                std::size_t length, unsigned timeout, int result)
    {
        ++calls_;
        mix(static_cast<unsigned char>(kind), 1);
        mix(a, 2); mix(b, 2); mix(c, 2); mix(d, 2);
        mix(length, 8); mix(timeout, 4);
        mix(static_cast<std::uint32_t>(result), 4);
    }
    void bytes(const std::uint8_t* data, std::size_t length)
    {
        if (!data) return;
        for (std::size_t i = 0; i < length; ++i) mix(data[i], 1);
    }

    Transactions& inner_;
    std::uint64_t hash_ = kOffset;
    std::size_t calls_ = 0;
};

} // namespace opticbook4800_test

#endif // TESTS_SANE_USB_TRANSCRIPT_H
