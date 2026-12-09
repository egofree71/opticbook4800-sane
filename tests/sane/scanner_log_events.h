// SPDX-License-Identifier: GPL-2.0-or-later

// Test helper: reads the session events recorded in scanner.log.
//
// The persistent log holds one record per line:
//   <ISO-8601 local time> <pid> <LEVEL> <component>: <text>
// Session events (component "session") are the journal entries that drive the
// scan state machine; every other component is diagnostic context. Harnesses
// that assert on the event sequence use session_events() so that they do not
// depend on timestamps, process ids or diagnostic wording.
#pragma once

#include <fstream>
#include <sstream>
#include <string>

namespace scanner_log {

/** Returns the text after "<LEVEL> session: " when line is a session record. */
inline bool session_event(const std::string& line, std::string& event)
{
    static const std::string marker = " session: ";
    const auto at = line.find(marker);
    if (at == std::string::npos) return false;
    // Everything before the marker must be "<timestamp> <pid> <LEVEL>".
    std::istringstream head(line.substr(0, at));
    std::string timestamp, pid, level, extra;
    if (!(head >> timestamp >> pid >> level) || (head >> extra)) return false;
    event = line.substr(at + marker.size());
    return !event.empty();
}

/** Session events in order, each terminated by '\n'. Missing file yields "". */
inline std::string session_events(const std::string& path)
{
    std::ifstream file(path);
    std::string line, event, out;
    while (std::getline(file, line))
        if (session_event(line, event)) out += event + '\n';
    return out;
}

/** Number of session records equal to event. */
inline unsigned count_event(const std::string& path, const std::string& event)
{
    std::ifstream file(path);
    std::string line, found;
    unsigned count = 0;
    while (std::getline(file, line))
        if (session_event(line, found) && found == event) ++count;
    return count;
}

/** True when any record of the file contains @p text (message wording checks). */
inline bool contains(const std::string& path, const std::string& text)
{
    std::ifstream file(path);
    std::ostringstream all;
    all << file.rdbuf();
    return all.str().find(text) != std::string::npos;
}

}  // namespace scanner_log
