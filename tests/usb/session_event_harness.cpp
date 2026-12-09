// SPDX-License-Identifier: GPL-2.0-or-later

/** @file @brief SessionEvent names and journal transitions against the former string rules. */
#include "../../sane/backend/opticbook4800/opticbook4800_scan_journal.h"
#include <iostream>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

using namespace opticbook4800;

namespace {
void check(bool condition, const std::string& why)
{
    if (!condition) throw std::runtime_error(why);
}

/**
 * The string-based admission and provenance rules that ScanJournal used before
 * SessionEvent existed, kept verbatim as an independent reference model.
 */
struct Reference {
    std::string last;
    bool lock_stop = false;
    bool recovery_stop = false;
    bool recovery_since_scan = false;
    bool motor_event = false;
    bool lock_homed = false;

    void record(const std::string& entry)
    {
        last = entry;
        if (entry == "SESSION_POWERED" || entry == "LOCK_POWER") motor_event = true;
        if (entry == "LOCK_HOMED" || entry == "LOCK_SHALLOW_HOMED") {
            motor_event = false;
            lock_homed = true;
            lock_stop = true;
        } else if (entry == "LOCK_POWER" || entry == "SESSION_POWERED" ||
                   entry == "RECOVERY_POWER" || entry == "HOME_COLD_OBSERVED") {
            lock_stop = false;
        }
        if (entry == "RECOVERY_HOMED") recovery_stop = true;
        else if (entry == "LOCK_POWER" || entry == "SESSION_POWERED" || entry == "RECOVERY_POWER")
            recovery_stop = false;
        if (entry == "RECOVERY_POWER" || entry == "HOME_COLD_OBSERVED") recovery_since_scan = true;
        if (entry == "SCAN_RESTED" || entry == "CANCEL_RESTED") recovery_since_scan = false;
    }
    bool clear_to_start() const
    {
        return last.empty() || last == "SCAN_RESTED" || last == "CANCEL_RESTED" ||
               last == "ABORTED_PREPOWER" || last == "LOCK_RESTED" ||
               last == "RECOVERY_HOMED" || last == "HOME_COLD_OBSERVED";
    }
};

std::vector<SessionEvent> all_events()
{
    std::vector<SessionEvent> events;
    for (int i = static_cast<int>(SessionEvent::NONE) + 1;
         i <= static_cast<int>(SessionEvent::VALIDATION_CAL_IDLE); ++i)
        events.push_back(static_cast<SessionEvent>(i));
    return events;
}

void compare(const ScanJournal& journal, const Reference& ref, const std::string& context)
{
    check(std::string(event_name(journal.last_state())) ==
              (ref.last.empty() ? "NONE" : ref.last), context + ": last state");
    check(journal.clear_to_start() == ref.clear_to_start(), context + ": clear_to_start");
    check(journal.carriage_at_lock_stop() == ref.lock_stop, context + ": lock stop");
    check(journal.carriage_at_recovery_stop() == ref.recovery_stop, context + ": recovery stop");
    check(journal.recovery_since_scan() == ref.recovery_since_scan, context + ": recovery latch");
    check(journal.motor_event_recorded() == ref.motor_event, context + ": motor event");
    check(journal.lock_homed_recorded() == ref.lock_homed, context + ": lock homed");
}
} // namespace

int main(int argc, char** argv)
{
    try {
        check(argc == 2, "directory required");
        const auto events = all_events();
        check(events.size() == 47, "unexpected number of session events");

        // Names are stable log text: unique, upper case, short, no spaces.
        std::set<std::string> names;
        for (const SessionEvent event : events) {
            const std::string name = event_name(event);
            check(!name.empty() && name.size() <= 32 && name != "NONE", "invalid event name " + name);
            for (const char c : name)
                check((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_',
                      "invalid character in " + name);
            check(names.insert(name).second, "duplicate event name " + name);
        }

        // Every ordered pair of events, from a fresh session, matches the reference model.
        std::size_t pairs = 0;
        for (const SessionEvent first : events)
            for (const SessionEvent second : events) {
                ScanJournal::SessionState session;
                ScanJournal journal(argv[1], session, true, true);
                Reference ref;
                const std::string context = std::string(event_name(first)) + "," + event_name(second);
                compare(journal, ref, context + " initial");
                check(journal.record(first), "record refused " + context);
                ref.record(event_name(first));
                compare(journal, ref, context + " after first");
                check(journal.record(second), "record refused " + context);
                ref.record(event_name(second));
                compare(journal, ref, context + " after second");
                ++pairs;
            }

        // NONE is the initial state, never a transition: refused, state unchanged.
        ScanJournal::SessionState session;
        ScanJournal journal(argv[1], session, true, true);
        check(journal.record(SessionEvent::SCAN_RESTED), "seed");
        check(!journal.record(SessionEvent::NONE), "NONE was accepted");
        check(journal.last_state() == SessionEvent::SCAN_RESTED, "NONE changed the state");

        std::cout << "SESSION_EVENT_OK events=" << events.size() << " pairs=" << pairs << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
