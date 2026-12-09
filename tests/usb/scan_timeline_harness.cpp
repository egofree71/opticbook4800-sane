// SPDX-License-Identifier: GPL-2.0-or-later

/** @file @brief Phase durations of a scan request, from deterministic instants. */
#include "../../sane/backend/opticbook4800/opticbook4800_scan_journal.h"
#include <iostream>
#include <stdexcept>
#include <string>

using namespace opticbook4800;
using Outcome = ScanTimeline::Outcome;

namespace {
void check(bool condition, const std::string& why)
{
    if (!condition) throw std::runtime_error(why);
}
void equal(const std::string& got, const std::string& expected, const std::string& what)
{
    check(got == expected, what + ": got '" + got + "', expected '" + expected + "'");
}
ScanTimeline::Time at(long long ms)
{
    return ScanTimeline::Time() + std::chrono::milliseconds(ms);
}
} // namespace

int main(int argc, char** argv)
{
    try {
        check(argc == 2, "directory required");
        const ScanTimeline::Clock::duration none = std::chrono::milliseconds(0);

        // Formatting: milliseconds, rounded down, never negative.
        equal(ScanTimeline::seconds(none), "0.000 s", "zero");
        equal(ScanTimeline::seconds(std::chrono::nanoseconds(1999999)), "0.001 s", "round down");
        equal(ScanTimeline::seconds(std::chrono::milliseconds(9208)), "9.208 s", "seconds");
        equal(ScanTimeline::seconds(std::chrono::milliseconds(-5)), "0.000 s", "negative");
        equal(ScanTimeline::seconds(std::chrono::minutes(3)), "180.000 s", "minutes");

        // Complete scan: the three phases add up to the total.
        {
            ScanTimeline t;
            equal(t.phases(at(100), Outcome::COMPLETE), "", "not begun");
            t.begin(at(0));
            t.note(SessionEvent::BEGIN_SCAN, at(10));              // not a milestone
            t.note(SessionEvent::MAIN_SCAN_SENT, at(2872));
            t.note(SessionEvent::MAIN_SCAN_SENT, at(9999));        // first occurrence only
            t.note(SessionEvent::IMAGE_COMPLETE, at(6669));
            equal(t.phases(at(9208), Outcome::COMPLETE),
                  "preparation 2.872 s, acquisition 3.797 s, return and finalization 2.539 s",
                  "complete");
            equal(t.total(at(9208)), "9.208 s", "complete total");
            equal(t.cancellation(), "", "no cancellation");
        }

        // Cancelled during the image: the return belongs to the cancellation time.
        {
            ScanTimeline t;
            t.begin(at(0));
            t.note(SessionEvent::MAIN_SCAN_SENT, at(2872));
            t.note(SessionEvent::CANCEL_REQUESTED, at(4000));
            t.note(SessionEvent::IMAGE_INTERRUPTED, at(4023));
            t.note(SessionEvent::CANCEL_RESTED, at(6161));
            equal(t.phases(at(6735), Outcome::CANCELLED),
                  "preparation 2.872 s, acquisition 1.151 s (interrupted)", "cancelled");
            equal(t.cancellation(), "2.161 s", "cancellation time");
            equal(t.total(at(6735)), "6.735 s", "cancelled total");
        }

        // Phases that were never reached are not reported.
        {
            ScanTimeline t;
            t.begin(at(0));
            equal(t.phases(at(500), Outcome::FAILED), "preparation 0.500 s (not completed)", "failed early");
            equal(t.phases(at(300), Outcome::CANCELLED), "preparation 0.300 s (interrupted)", "cancelled early");
            t.note(SessionEvent::MAIN_SCAN_SENT, at(1000));
            equal(t.phases(at(2500), Outcome::FAILED),
                  "preparation 1.000 s, acquisition 1.500 s (not completed)", "failed in image");
            t.note(SessionEvent::IMAGE_COMPLETE, at(4000));
            equal(t.phases(at(5000), Outcome::FAILED),
                  "preparation 1.000 s, acquisition 3.000 s, return and finalization 1.000 s (not completed)",
                  "failed in return");
            // A cancellation requested but never rested has no duration.
            t.note(SessionEvent::CANCEL_REQUESTED, at(4500));
            equal(t.cancellation(), "", "unfinished cancellation");
        }

        // begin() forgets the previous request.
        {
            ScanTimeline t;
            t.begin(at(0));
            t.note(SessionEvent::MAIN_SCAN_SENT, at(10));
            t.begin(at(100));
            equal(t.phases(at(150), Outcome::FAILED), "preparation 0.050 s (not completed)", "reset");
        }

        // The journal feeds the timeline from the transitions it records.
        {
            ScanJournal::SessionState session;
            ScanJournal journal(argv[1], session, true, true);
            journal.timeline().begin(ScanTimeline::Clock::now());
            check(journal.record(SessionEvent::BEGIN_SCAN), "record BEGIN_SCAN");
            check(journal.record(SessionEvent::MAIN_SCAN_SENT), "record MAIN_SCAN_SENT");
            check(journal.record(SessionEvent::IMAGE_COMPLETE), "record IMAGE_COMPLETE");
            const std::string phases =
                journal.timeline().phases(ScanTimeline::Clock::now(), Outcome::COMPLETE);
            check(phases.find("preparation ") == 0 && phases.find(", acquisition ") != std::string::npos &&
                  phases.find(", return and finalization ") != std::string::npos,
                  "journal did not feed the timeline: " + phases);
        }

        std::cout << "SCAN_TIMELINE_OK\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
