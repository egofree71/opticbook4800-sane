// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/**
 * @file
 * @brief Host pause after every GL845 vendor control-IN request.
 *
 * Derived (binary analysis, vendor driver 1.4.30.0): every control-IN
 * read ends with a 0.1 ms pause on success or failure; writes do not.
 * Observed (USB, 300 dpi): the minimum post-read gap is 106.8 us.
 * See HARDWARE.md for timing evidence.
 *
 * Hypothesis: the gap may prevent intermittent LIBUSB_ERROR_PIPE reads;
 * a controller requirement is not established. The pause is not a retry
 * and does not change request contents, ordering or error handling.
 */
#ifndef BACKEND_OPTICBOOK4800_USB_PACING_H
#define BACKEND_OPTICBOOK4800_USB_PACING_H

#include <chrono>
#include <thread>

namespace opticbook4800_usb {

/** Minimum host idle time after a vendor control-IN completion (Windows: 0.1 ms). */
constexpr std::chrono::microseconds kControlInRecovery{100};

/**
 * @brief Return no earlier than kControlInRecovery after @p completed.
 *
 * Call right after a control-IN transfer has returned, whatever its result,
 * so that the next request (control or bulk) cannot follow it sooner.
 * Monotonic clock; a sleep that ends early (signal) is simply resumed.
 */
inline void wait_after_control_in(std::chrono::steady_clock::time_point completed)
{
    const auto deadline = completed + kControlInRecovery;
    for (auto now = std::chrono::steady_clock::now(); now < deadline;
         now = std::chrono::steady_clock::now())
        std::this_thread::sleep_for(deadline - now);
}

} // namespace opticbook4800_usb

#endif
