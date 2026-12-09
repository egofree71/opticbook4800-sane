// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_SCAN_TIMELINE_H
#define BACKEND_OPTICBOOK4800_SCAN_TIMELINE_H

/** @file @brief Wall-clock milestones of one scan request and their end-of-scan summary. */
#include "opticbook4800_session_event.h"

#include <chrono>
#include <cstdio>
#include <string>

namespace opticbook4800 {

/**
 * @brief Durations of one request, from the session transitions the journal records.
 *
 * Every instant comes from std::chrono::steady_clock and is taken at a
 * transition the journal records anyway, never inside a USB transfer loop.
 * The phases partition the request, so they add up to the total:
 *
 * - preparation: request start to MAIN_SCAN_SENT (admission, E1, LockPosition,
 *   calibration and positioning);
 * - acquisition: MAIN_SCAN_SENT to IMAGE_COMPLETE. It spans the carriage
 *   scan and the host reads of the image; it is not the time spent in USB
 *   transfers alone;
 * - return and finalization: IMAGE_COMPLETE to the end of the request (the
 *   carriage back at HOME and verified, image published to the frontend).
 *
 * A phase that was not reached is never reported. One that started but did
 * not finish is reported up to the point it stopped and marked.
 */
class ScanTimeline {
public:
    using Clock = std::chrono::steady_clock;
    using Time = Clock::time_point;
    enum class Outcome { COMPLETE, CANCELLED, FAILED };

    /** Starts a new request at @p now, forgetting any earlier milestones. */
    void begin(Time now) noexcept
    {
        *this = ScanTimeline();
        start_ = now;
        begun_ = true;
    }

    bool begun() const noexcept { return begun_; }
    Time start() const noexcept { return start_; }

    /** Notes the first occurrence of a milestone transition; others are ignored. */
    void note(SessionEvent event, Time now) noexcept
    {
        switch (event) {
        case SessionEvent::MAIN_SCAN_SENT: set(main_scan_sent_, now); break;
        case SessionEvent::IMAGE_COMPLETE: set(image_complete_, now); break;
        case SessionEvent::IMAGE_INTERRUPTED: set(image_interrupted_, now); break;
        case SessionEvent::CANCEL_REQUESTED: set(cancel_requested_, now); break;
        case SessionEvent::CANCEL_RESTED: set(cancel_rested_, now); break;
        default: break;
        }
    }

    /** "3.797 s" for a non-negative duration, rounded down to the millisecond. */
    static std::string seconds(Clock::duration duration)
    {
        long long ms = std::chrono::duration_cast<std::chrono::milliseconds>(duration).count();
        if (ms < 0) ms = 0;
        char text[40];
        std::snprintf(text, sizeof text, "%lld.%03lld s", ms / 1000, ms % 1000);
        return text;
    }

    /** Time from the start of the request to @p end. */
    std::string total(Time end) const { return seconds(end - start_); }

    /**
     * Phases reached by a request that ended at @p end, for example
     * "preparation 2.872 s, acquisition 3.797 s, return and finalization 2.539 s".
     * Empty when the request was never begun.
     */
    std::string phases(Time end, Outcome outcome) const
    {
        if (!begun_) return std::string();
        const char* const unfinished =
            outcome == Outcome::CANCELLED ? " (interrupted)" : " (not completed)";
        std::string text = "preparation " + seconds((main_scan_sent_.set ? main_scan_sent_.at : end) - start_);
        if (!main_scan_sent_.set) return text + unfinished;

        // An interrupted acquisition ends where the cancellation was noticed;
        // the carriage return that follows belongs to the cancellation time.
        Time acquisition_end = end;
        if (image_complete_.set) acquisition_end = image_complete_.at;
        else if (image_interrupted_.set) acquisition_end = image_interrupted_.at;
        else if (cancel_requested_.set) acquisition_end = cancel_requested_.at;
        text += ", acquisition " + seconds(acquisition_end - main_scan_sent_.at);
        if (!image_complete_.set) return text + unfinished;

        text += ", return and finalization " + seconds(end - image_complete_.at);
        if (outcome == Outcome::FAILED) text += " (not completed)";
        return text;
    }

    /** Time from CANCEL_REQUESTED to CANCEL_RESTED; empty if either was not reached. */
    std::string cancellation() const
    {
        if (!cancel_requested_.set || !cancel_rested_.set) return std::string();
        return seconds(cancel_rested_.at - cancel_requested_.at);
    }

private:
    struct Mark {
        bool set = false;
        Time at;
    };

    static void set(Mark& mark, Time now) noexcept
    {
        if (!mark.set) {
            mark.set = true;
            mark.at = now;
        }
    }

    bool begun_ = false;
    Time start_;
    Mark main_scan_sent_, image_complete_, image_interrupted_, cancel_requested_, cancel_rested_;
};

} // namespace opticbook4800
#endif // BACKEND_OPTICBOOK4800_SCAN_TIMELINE_H
