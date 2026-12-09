// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef OPTICBOOK4800_SANE_BUTTONS_H
#define OPTICBOOK4800_SANE_BUTTONS_H

/**
 * @file
 * @brief Front-panel button events of the OpticBook 4800 as SANE sensors.
 *
 * Event decoding and the polling policy behind the backend's read-only
 * sensor options (`button-color`, `button-gray`, `button-bw`,
 * `button-delete`). This header has no USB code: a ButtonEventSource
 * performs one bounded read of the interrupt endpoint, the ButtonMonitor
 * decides when to read and what a frontend sees. No read, here or in a
 * source, ever writes to the scanner or starts a motor.
 *
 * Exposing a press is all the backend does. Starting an acquisition is the
 * frontend's decision. SANE provides no event channel: frontends must poll the options
 * (docs/DEVELOPMENT.md, "Physical buttons").
 */

#include <array>
#include <cstdint>
#include <string>

namespace opticbook4800 {
namespace saneapi {

/** The four front-panel buttons, in the order of the sensor options. */
enum class PanelButton { COLOR = 0, GRAY, BLACK_WHITE, DELETE };
constexpr std::size_t kPanelButtonCount = 4;

/**
 * @brief Event byte of each button on interrupt endpoint 0x83.
 *
 * Observed (USB, Windows and Linux): 0x20 Color, 0x08 Gray, 0x04 B&W;
 * Linux hardware also confirms Delete=0x40. Vendor configuration declares
 * four interrupt-driven buttons (BUTTONID="64,32,8,4"). See HARDWARE.md,
 * "Physical buttons".
 */
constexpr std::array<std::uint8_t, kPanelButtonCount> kButtonCodes{{0x20, 0x08, 0x04, 0x40}};
/** Names used in the backend log, indexed by PanelButton. */
constexpr const char* kButtonNames[kPanelButtonCount] = {"color", "gray", "bw", "delete"};

/**
 * @brief The button of one event byte.
 * @param code Byte received from endpoint 0x83.
 * @param[out] button Set only when the result is true.
 * @return True for exactly one of kButtonCodes; false for any other byte,
 *         including several known bits at once (never guessed).
 */
inline bool decode_button(std::uint8_t code, PanelButton& button)
{
    for (std::size_t i = 0; i < kButtonCodes.size(); ++i) {
        if (code == kButtonCodes[i]) {
            button = static_cast<PanelButton>(i);
            return true;
        }
    }
    return false;
}

/** Outcome of one bounded read of the interrupt endpoint. */
struct ButtonRead {
    enum class Kind {
        NONE,    ///< The read timed out: no pending event.
        EVENT,   ///< One byte received (see code).
        BUSY,    ///< Interface claimed by another handle (another process scans or polls).
        ERROR    ///< Any other failure: absent device, permission, USB error.
    };
    Kind kind = Kind::NONE;
    std::uint8_t code = 0;   ///< Valid for EVENT only.
    std::string detail;      ///< Short diagnostic for BUSY / ERROR.
    unsigned connection = 0; ///< Attachment identity, if known (bus/address).
};

/**
 * @brief One bounded, read-only access to the button endpoint.
 *
 * Implementations claim the USB interface only for the duration of one
 * call, never retry, never clear a halt and never send a control or bulk
 * transfer.
 */
class ButtonEventSource {
public:
    virtual ~ButtonEventSource() = default;
    /**
     * @param timeout_ms Bound of the interrupt read (kButtonReadTimeoutMs).
     * @return NONE, one EVENT, BUSY or ERROR; never throws.
     */
    virtual ButtonRead read_event(unsigned timeout_ms) = 0;
};

/**
 * Software policy: interrupt read bound. Observed (USB): the endpoint
 * descriptor has bInterval 8 at high speed (16 ms) and a pending event was
 * delivered 3 ms after Windows submitted its read; Windows itself waits
 * about 60 ms per read. Two intervals keep a polling frontend responsive.
 */
constexpr unsigned kButtonReadTimeoutMs = 32;
/** Software policy: at most one endpoint read per this period (ms); option
 *  reads in between return the latched values. */
constexpr unsigned kButtonMinRefreshMs = 200;
/**
 * Software policy: a poll later than this (ms) after the previous
 * successful one has lost continuity.
 */
constexpr unsigned kButtonContinuityGapMs = 3000;
/** Software policy: bound of the reads of one drain. */
constexpr unsigned kButtonMaxDrainReads = 4;
/**
 * Software policy: a latched press not queried within this time (ms) is
 * discarded, so that a press can never be presented long after it was made
 * (for example to a frontend that reads only some of the sensors).
 */
constexpr unsigned kButtonLatchLifetimeMs = 2000;

/**
 * @brief Polling policy: when to read the endpoint, what a frontend sees.
 *
 * Each press is presented once: the option of its button reads true at the
 * next query, then false (a 0 -> 1 -> 0 sequence for any poller).
 *
 * Software policy (no concurrent scans, no accumulation of requests):
 *  - the endpoint is never read while this handle acquires; the device
 *    keeps such presses (observed on Windows);
 *  - whenever continuity is lost (first poll of a handle, its own
 *    acquisition, a BUSY or ERROR read, or a gap longer than
 *    kButtonContinuityGapMs), every latched press is discarded at once and
 *    the next poll is a *drain*: it reads until the endpoint is empty (at
 *    most kButtonMaxDrainReads reads) and discards what it reads. A press
 *    made while nobody was listening, during a scan or during its return to
 *    HOME therefore never starts a later scan;
 *  - a latched press expires after kButtonLatchLifetimeMs;
 *  - acquisition_started() clears every latched press: one start consumes
 *    every pending request;
 *  - unknown or combined codes are logged and ignored; a failure (BUSY,
 *    ERROR) is logged once per episode.
 *
 * Not thread-safe: the caller serializes every call (Device holds its mutex).
 */
class ButtonMonitor {
public:
    /** @param log Receives one line per discarded or unknown event and
     *             per source failure (rate-limited by the caller's polls). */
    ButtonMonitor(ButtonEventSource& source, void (*log)(const std::string&))
        : source_(source), log_(log) {}

    /**
     * @brief Value of one sensor option.
     * @param button The option's button.
     * @param now_ms Monotonic time in milliseconds.
     * @param acquiring True while this handle's acquisition runs: no read.
     * @return True once per presented press of @p button.
     */
    bool take(PanelButton button, std::uint64_t now_ms, bool acquiring)
    {
        refresh(now_ms, acquiring);
        const auto index = static_cast<std::size_t>(button);
        const bool value = latched_[index] &&
                           now_ms - latched_at_ms_[index] <= kButtonLatchLifetimeMs;
        latched_[index] = false;
        return value;
    }

    /** sane_start(): consumes every pending press; the next poll drains. */
    void acquisition_started() { lose_continuity(); }

    /** A descriptor observation establishes lost attachment continuity. Drain immediately on return. */
    void connection_changed()
    {
        lose_continuity();
        attempted_ = false;
        connection_ = 0;
    }

    /** True while at least one press is latched (tests). */
    bool latched() const
    {
        for (bool value : latched_)
            if (value) return true;
        return false;
    }

    /** Number of endpoint reads so far (tests). */
    unsigned reads() const { return reads_; }

private:
    /** Every latched press is discarded; the next poll drains. */
    void lose_continuity()
    {
        latched_.fill(false);
        continuous_ = false;
    }

    /**
     * Expires old presses and polls only when not acquiring and outside the minimum refresh
     * interval; drains stale events after continuity loss.
     */
    void refresh(std::uint64_t now_ms, bool acquiring)
    {
        if (acquiring) {
            lose_continuity();
            return;
        }
        for (std::size_t i = 0; i < kPanelButtonCount; ++i)
            if (latched_[i] && now_ms - latched_at_ms_[i] > kButtonLatchLifetimeMs)
                latched_[i] = false;
        if (succeeded_ && now_ms - last_success_ms_ > kButtonContinuityGapMs) lose_continuity();
        if (attempted_ && now_ms - last_attempt_ms_ < kButtonMinRefreshMs) return;
        attempted_ = true;
        last_attempt_ms_ = now_ms;
        if (!succeeded_) continuous_ = false;
        if (!continuous_) {
            drain(now_ms);
            return;
        }
        const ButtonRead read = next();
        // A complete disconnect/reconnect can happen between polls.
        // Discard its first event and drain residual reports before listening.
        if (read.connection && connection_ && read.connection != connection_) {
            connection_ = read.connection;
            lose_continuity();
            if (read.kind == ButtonRead::Kind::NONE) {
                continuous_ = true;
                last_success_ms_ = now_ms;
            } else if (read.kind == ButtonRead::Kind::EVENT) {
                log_("Event on changed USB attachment discarded");
                drain(now_ms, kButtonMaxDrainReads - 1);
            } else {
                fail(read);
            }
            return;
        }
        if (read.connection) connection_ = read.connection;
        switch (read.kind) {
        case ButtonRead::Kind::NONE:
            last_success_ms_ = now_ms;
            break;
        case ButtonRead::Kind::EVENT: {
            last_success_ms_ = now_ms;
            PanelButton button;
            if (decode_button(read.code, button)) {
                const auto index = static_cast<std::size_t>(button);
                latched_[index] = true;
                latched_at_ms_[index] = now_ms;
                log_("button event 0x" + hex(read.code) + " (" + kButtonNames[index] + ")");
            } else {
                log_("button event 0x" + hex(read.code) + " not recognized; ignored");
            }
            break;
        }
        case ButtonRead::Kind::BUSY:
        case ButtonRead::Kind::ERROR:
            fail(read);
            break;
        }
    }

    /**
     * Discards queued events up to the drain budget; resumes continuity only after an empty
     * endpoint read.
     */
    void drain(std::uint64_t now_ms, unsigned budget = kButtonMaxDrainReads)
    {
        for (unsigned i = 0; i < budget; ++i) {
            const ButtonRead read = next();
            if (read.connection) connection_ = read.connection;
            if (read.kind == ButtonRead::Kind::NONE) {
                continuous_ = true;
                succeeded_ = true;
                last_success_ms_ = now_ms;
                return;
            }
            if (read.kind != ButtonRead::Kind::EVENT) {
                fail(read);
                return;
            }
            // Never latched: whatever was pressed before listening is dropped.
            log_("button event 0x" + hex(read.code) +
                 " pressed while not listening (scan, return or idle frontend); discarded");
        }
        // Still not empty: stay out of continuity, drain again next time.
    }

    /**
     * Discards latches and reports a busy/error episode without repeating identical diagnostics.
     */
    void fail(const ButtonRead& read)
    {
        lose_continuity();
        // Software policy: one line per episode. BUSY is expected while
        // another process scans, ERROR while the scanner is switched off and
        // a poller still runs; the same failure is not repeated at every poll.
        const std::string line = read.kind == ButtonRead::Kind::BUSY
                                     ? "button endpoint busy: " + read.detail
                                     : "button endpoint read failed: " + read.detail;
        if (line != reported_failure_) log_(line);
        reported_failure_ = line;
    }

    /**
     * Reads one endpoint event with the configured timeout, increments the read count and
     * reports restored readability.
     */
    ButtonRead next()
    {
        ++reads_;
        ButtonRead read = source_.read_event(kButtonReadTimeoutMs);
        if (read.kind == ButtonRead::Kind::NONE || read.kind == ButtonRead::Kind::EVENT) {
            if (!reported_failure_.empty()) log_("button endpoint readable again");
            reported_failure_.clear();
        }
        return read;
    }

    /** Formats one byte as two lowercase hexadecimal digits. */
    static std::string hex(std::uint8_t value)
    {
        static const char digits[] = "0123456789abcdef";
        return std::string{digits[value >> 4], digits[value & 15]};
    }

    ButtonEventSource& source_;
    void (*log_)(const std::string&);
    std::array<bool, kPanelButtonCount> latched_{{false, false, false, false}};
    std::array<std::uint64_t, kPanelButtonCount> latched_at_ms_{{0, 0, 0, 0}};
    bool continuous_ = false;
    bool attempted_ = false;
    bool succeeded_ = false;
    std::string reported_failure_;   ///< Last failure logged; empty after a good read.
    std::uint64_t last_attempt_ms_ = 0;
    std::uint64_t last_success_ms_ = 0;
    unsigned reads_ = 0;
    unsigned connection_ = 0;
};

} // namespace saneapi
} // namespace opticbook4800

#endif
