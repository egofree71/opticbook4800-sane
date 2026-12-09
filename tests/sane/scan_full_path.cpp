// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Offline full-platen multiresolution RGB and hardware-gray integration and
 *        refusal regression.
 *
 * Uses the existing synthetic GL845; no real scanner is opened or driven.
 */
#include "gl845_scan_sim.h"
#include "scan_plan_fixture.h"
#include "../../sane/backend/opticbook4800/opticbook4800_afe_feedback.h"
#include "../../sane/backend/opticbook4800/opticbook4800_calibration.h"
#include "../../sane/backend/opticbook4800/opticbook4800_e1_core.h"
#include "../../sane/backend/opticbook4800/opticbook4800_motor_tables.h"
#include "../../sane/backend/opticbook4800/opticbook4800_scan_owner.h"

#include <algorithm>
#include <cctype>
#include <cstdio>

using namespace gl845sim;

namespace {
struct Collect final : RawImageOutput {
    std::vector<std::uint8_t> bytes;
    bool write(const std::uint8_t* data, std::size_t count) override {
        bytes.insert(bytes.end(), data, data + count);
        return true;
    }
};

struct Run {
    Gl845Sim sim;
    MemoryJournal journal;
    Collect output;
    ScanResult result{};
    bool port_failed = false;
    std::string port_reason;
    unsigned moves = 0;
    MainStartMode image = MainStartMode::RGB;        // port, owner, stages, run()
    MainStartMode port_image = MainStartMode::RGB;   // differs only in a fault case
    ScanProfile area = ScanProfile::FULL_PLATEN_300;

    void go() {
        const auto port_plan = fixture_scan_plan(area, port_image);
        const auto plan = fixture_scan_plan(area, image);
        BoundedScanUsbPort port(sim, journal, port_plan);
        ScanSetup setup(port, port, session_profile(area));
        RgbAfeFeedback feedback(area);
        ScanOwner owner(port, setup, feedback, plan);

        ScanPipeline candidate(owner, port, output, plan);
        result = candidate.run(image);
        port_failed = port.failed();
        port_reason = port.failure_reason();
        moves = port.move_commands();
    }
    static Run gray() {
        Run run;
        run.image = run.port_image = MainStartMode::GRAY;
        return run;
    }
};

unsigned occurrences(const std::vector<std::string>& entries, const std::string& value) {
    return static_cast<unsigned>(std::count(entries.begin(), entries.end(), value));
}

void complete() {
    Run scan;
    scan.go();
    check(scan.result.disposition == ScanDisposition::COMPLETE,
          "Full-area synthetic scan did not complete");
    check(!scan.port_failed && scan.sim.hazards.empty() && scan.sim.position == 0,
          "Full-area synthetic scan left the motor or port in the wrong state");
    check(scan.output.bytes.size() == 26950950 && scan.moves == 10,
          "Full-area image size or move count differs");
    check(scan.sim.regs[0x02] == 0x48 && scan.sim.regs[0x03] == 0x00,
          "Full-area HOME cleanup differs");
    check(occurrences(scan.journal.events, "MAIN_SCAN_SENT") == 1 &&
          occurrences(scan.journal.events, "SCAN_RESTED") == 1,
          "Full-area durable journal completion differs");
    for (const auto i : {0u, 4099u, 1000000u, 26950949u})
        check(scan.output.bytes[i] == Gl845Sim::image_byte(i),
              "Full-area synthetic bytes were changed");
    // Observed Windows full area: second feed is REG6A=31, FEEDL=000006;
    // the slow bright shading curve is 2625 steps, not the cropped 1750.
    check(occurrences(scan.sim.log, "W 6a=31") == 1 &&
          occurrences(scan.sim.log, "W 3e=00") > 0 &&
          occurrences(scan.sim.log, "W 3f=06") > 0,
          "Full-area positioning did not use the captured Windows values");
    // The full-area main start must use LINCNT=0DC3 and width=2550.
    check(occurrences(scan.sim.log, "W 20=64") == 1 &&
          occurrences(scan.sim.log, "W 26=0d") >= 1 &&
          occurrences(scan.sim.log, "W 27=c3") >= 1,
          "Full-area image geometry differs from the captured window");
    unsigned shade = 0;
    for (const auto& upload : scan.sim.uploads) {
        if (upload.address == 0x10014000) {
            ++shade;
            check(upload.logical_bytes == 31080 && upload.bytes.size() == 31232,
                  "Full-area shading has wrong logical or padded size");
        }
    }
    check(shade == 2, "Full-area scan did not upload two shading tables");
}

std::string pair_text(const StagePair& pair) {
    char text[16];
    std::snprintf(text, sizeof text, "W %02x=%02x", pair.address, pair.value);
    return text;
}

// Hardware gray (docs/HARDWARE.md, "Scan modes at 300 dpi"): the RGB
// calibration unchanged, then the Windows gray layout, positioning and main
// bytes. Every other host write, upload, AFE word and action is identical.
void gray() {
    Run color;
    color.go();
    Run scan = Run::gray();
    scan.go();
    check(scan.result.disposition == ScanDisposition::COMPLETE && !scan.port_failed &&
          scan.sim.hazards.empty() && scan.sim.position == 0 && scan.moves == 10,
          "Full-area gray scan did not complete at HOME");
    check(scan.output.bytes.size() == 8953050, "Gray frame is not 2550 x 3511 bytes");
    for (const auto i : {0u, 2549u, 2550u, 4099u, 1000000u, 8953049u})
        check(scan.output.bytes[i] == Gl845Sim::image_byte(i), "Gray bytes were changed");
    check(scan.journal.events == color.journal.events,
          "Gray journal events differ from the RGB sequence");
    check(scan.sim.regs[0x02] == 0x48 && scan.sim.regs[0x03] == 0x00 &&
          scan.sim.regs[0x04] == 0x2a && scan.sim.regs[0xf8] == 0x23,
          "Gray rest state differs (REG04/REGF8 stay gray until the next E1)");

    // The gray log is the RGB log with the 28 layout pairs inserted before
    // the positioning batch and six substituted bytes.
    std::vector<std::string> expected = color.sim.log;
    const auto feed = std::find(expected.begin(), expected.end(), "W 3f=a0");
    check(feed != expected.end(), "RGB calibration feed not found");
    // Positioning batch: its first pair is REG01=0x22 followed by REG04.
    auto position = expected.end();
    for (auto it = expected.begin(); it + 1 < expected.end(); ++it)
        if (*it == "W 01=22" && *(it + 1) == "W 04=22") position = it;
    check(position != expected.end(), "RGB positioning batch not found");
    const struct { const char* from; const char* to; } changes[] = {
        {"W 04=22", "W 04=2a"}, {"W 6a=31", "W 6a=37"}, {"W 20=64", "W 20=22"},
        {"W 27=c3", "W 27=b7"}, {"W 36=0b", "W 36=20"}, {"W 37=a1", "W 37=6d"},
        {"READ 26950950", "READ 8953050"}};
    for (const auto& change : changes) {
        auto it = std::find(position, expected.end(), change.from);
        check(it != expected.end(), "RGB byte to substitute not found after positioning");
        *it = change.to;
    }
    std::vector<std::string> layout;
    for (const auto& pair : kGrayMemoryLayoutPairs) layout.push_back(pair_text(pair));
    const auto at = position - expected.begin();
    expected.insert(expected.begin() + at, layout.begin(), layout.end());
    check(scan.sim.log == expected, "Gray host traffic differs beyond the documented bytes");
    check(occurrences(scan.sim.log, "W f8=23") == 1 && occurrences(scan.sim.log, "W 6a=37") == 1,
          "Gray layout or feed split written more than once");
}

void gray_refusals() {
    // Cropped window: no gray reference exists; refused before any write.
    Run crop = Run::gray();
    crop.area = ScanProfile::CAPTURED_CROP;
    crop.go();
    bool wrote = false;
    for (const auto& entry : crop.sim.log) wrote = wrote || entry.compare(0, 2, "W ") == 0;
    check(crop.result.disposition == ScanDisposition::BLOCKED_BEFORE_MOTION && !wrote &&
          crop.journal.events.empty() && crop.port_failed,
          "Gray on the cropped window was not refused before any write");
    // BINARY is a Windows output label, not an acquisition of this port.
    Run binary;
    binary.image = binary.port_image = MainStartMode::BINARY;
    binary.go();
    check(binary.result.disposition == ScanDisposition::BLOCKED_BEFORE_MOTION &&
          binary.sim.log.empty() && binary.journal.events.empty(),
          "BINARY acquisition was not refused before any USB request");
    // Owner and stages in gray over an RGB port: the positioned REG6A check
    // refuses before the main image (the carriage has moved: recovery).
    Run mixed = Run::gray();
    mixed.port_image = MainStartMode::RGB;
    mixed.go();
    check(mixed.result.disposition == ScanDisposition::RECOVERY_REQUIRED &&
          occurrences(mixed.journal.events, "MAIN_SCAN_SENT") == 0,
          "Mixed RGB port / gray owner reached the main image");
    // A failed upload during the gray session never starts the main image.
    Run failed_table = Run::gray();
    failed_table.sim.fail_upload_after = 6;
    failed_table.go();
    check(failed_table.result.disposition != ScanDisposition::COMPLETE &&
          occurrences(failed_table.journal.events, "MAIN_SCAN_SENT") == 0,
          "Gray upload failure incorrectly started the main image");
    // The positioning feed never reports its end: no main image.
    Run stuck = Run::gray();
    stuck.sim.feed_never_ends = true;
    stuck.go();
    check(stuck.result.disposition == ScanDisposition::RECOVERY_REQUIRED &&
          occurrences(stuck.journal.events, "MAIN_SCAN_SENT") == 0,
          "Gray feed timeout incorrectly started the main image");
}

bool contains_batch(const std::vector<std::string>& log, const char* windows) {
    // `windows`: "aa=vv aa=vv ..." as one Windows register transfer.
    std::vector<std::string> wanted;
    std::string text(windows);
    for (std::size_t at = 0; at < text.size(); at += 6) {
        std::string pair = text.substr(at, 5);
        for (auto& c : pair) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        wanted.push_back("W " + pair);
    }
    return std::search(log.begin(), log.end(), wanted.begin(), wanted.end()) != log.end();
}

// Full platen at 150 dpi. Expected batches: observed (USB, Windows
// full-platen RGB 150 dpi, 2026-11-20), pair for pair; the
// main batch without its leading REG02=0x30, sent alone by the port.
void dpi150() {
    Run scan;
    scan.area = ScanProfile::FULL_PLATEN_150;
    scan.go();
    check(scan.result.disposition == ScanDisposition::COMPLETE && !scan.port_failed &&
          scan.sim.hazards.empty() && scan.sim.position == 0 && scan.moves == 10,
          "150-dpi RGB scan did not complete at HOME");
    check(scan.output.bytes.size() == 13486044, "150-dpi RGB frame is not 1276 x 3523 x 3");
    for (const auto i : {0u, 3827u, 3828u, 13486043u})
        check(scan.output.bytes[i] == Gl845Sim::image_byte(i), "150-dpi bytes were changed");
    const char* const windows[] = {
        "01=02 04=62 05=40 3D=00 3E=00 3F=01 22=01 23=01 02=00 34=14 30=00 31=43 32=0A "
        "33=3B 2C=02 2D=58 1F=01 1E=11 69=01 0D=07 21=01 25=00 26=00 27=20 35=00 36=0B "
        "37=A2 20=09",
        "01=22 04=62 05=40 3D=00 3E=00 3F=01 22=01 23=01 34=14 30=00 31=43 32=0A 33=3B "
        "2C=02 2D=58 02=10 1F=00 1E=11 69=01 0D=07 1C=00 38=0D 39=AC 10=00 11=00 12=00 "
        "13=00 14=00 15=00 21=08 24=08 35=00",
        "36=0B 37=A2 20=25 25=00 26=00 27=30",
        "01=22 04=22 05=48 3D=00 3E=00 3F=06 22=80 23=80 1C=00 38=0D 39=AC 34=14 30=00 "
        "31=43 32=0A 33=3B 2C=02 2D=58 1E=10 10=00 11=00 12=00 13=00 14=00 15=00 21=49 "
        "24=49 02=18 6A=2F",
        "3D=00 3E=00 3F=01 38=0D 39=AC 1C=00 10=00 11=00 12=00 13=00 14=00 15=00 6A=FF "
        "69=01 0D=07 35=00 36=0B 37=02 20=32 25=00 26=0D 27=C3 C5=00 C6=00 C7=00 C8=00 "
        "C9=00 CA=00 BD=00 BE=07"};
    for (const auto* batch : windows)
        check(contains_batch(scan.sim.log, batch), "150-dpi batch differs from Windows");
    check(occurrences(scan.sim.log, "READ 244992") == 1 &&
          occurrences(scan.sim.log, "READ 367488") == 1,
          "150-dpi dark/bright reads are not 1276 x 6 x 32 / 48 bytes");
    unsigned shade = 0;
    for (const auto& upload : scan.sim.uploads)
        if (upload.address == 0x10014000) {
            ++shade;
            check(upload.logical_bytes == 15552 && upload.bytes.size() == 15872,
                  "150-dpi shading has wrong logical or padded size (Windows: 15552)");
        }
    check(shade == 2, "150-dpi scan did not upload two shading tables");
    // Same journal and REG0F sequence as the full-platen 300-dpi scan.
    Run full;
    full.go();
    check(scan.journal.events == full.journal.events, "150-dpi journal differs from 300 dpi");

    Run gray = Run::gray();
    gray.area = ScanProfile::FULL_PLATEN_150;
    gray.go();
    check(gray.result.disposition == ScanDisposition::COMPLETE && !gray.port_failed &&
          gray.output.bytes.size() == 4480036 && gray.sim.position == 0,
          "150-dpi gray scan did not complete with 1276 x 3511 bytes");
    // Derived: the gray feed 48 steps further (430 = 8 x 53 + 6), gray main.
    check(occurrences(gray.sim.log, "W 6a=35") == 1 && occurrences(gray.sim.log, "W f8=23") == 1 &&
          contains_batch(gray.sim.log, "35=00 36=1F 37=CE 20=11 25=00 26=0D 27=B7"),
          "150-dpi gray positioning or main bytes differ");
    Run stuck;
    stuck.area = ScanProfile::FULL_PLATEN_150;
    stuck.sim.fail_upload_after = 6;
    stuck.go();
    check(stuck.result.disposition != ScanDisposition::COMPLETE &&
          occurrences(stuck.journal.events, "MAIN_SCAN_SENT") == 0,
          "150-dpi upload failure incorrectly started the main image");
}

// Full platen at 100 dpi. Expected batches: observed (USB, Windows cold
// 100-dpi capture of 2026-11-21, scanner powered on with Book Pavilion
// running), pair for pair; the main batch without its leading REG02=0x30,
// sent alone by the port. The gray bytes are derived (docs/HARDWARE.md).
void dpi100() {
    Run full;
    full.go();
    Run scan;
    scan.area = ScanProfile::FULL_PLATEN_100;
    scan.go();
    check(scan.result.disposition == ScanDisposition::COMPLETE && !scan.port_failed &&
          scan.sim.hazards.empty() && scan.sim.position == 0 && scan.moves == full.moves,
          "100-dpi RGB scan did not complete at HOME");
    check(scan.output.bytes.size() == 8983650, "100-dpi RGB frame is not 850 x 3523 x 3");
    for (const auto i : {0u, 2549u, 2550u, 8983649u})
        check(scan.output.bytes[i] == Gl845Sim::image_byte(i), "100-dpi bytes were changed");
    const char* const windows[] = {
        "01=02 04=62 05=40 3D=00 3E=00 3F=01 22=01 23=01 02=00 34=14 30=00 31=43 32=0A "
        "33=39 2C=01 2D=90 1F=01 1E=10 69=01 0D=07 21=01 25=00 26=00 27=20 35=00 36=0B "
        "37=37 20=06",
        "01=22 04=62 05=40 3D=00 3E=00 3F=01 22=01 23=01 34=14 30=00 31=43 32=0A 33=39 "
        "2C=01 2D=90 02=10 1F=00 1E=10 69=01 0D=07 1C=00 38=0D 39=AC 10=00 11=00 12=00 "
        "13=00 14=00 15=00 21=17 24=17 35=00",
        "36=0B 37=37 20=25 25=00 26=00 27=30",
        "01=22 04=22 05=48 3D=00 3E=00 3F=02 22=80 23=80 1C=00 38=0D 39=AC 34=14 30=00 "
        "31=43 32=0A 33=39 2C=01 2D=90 1E=10 10=00 11=00 12=00 13=00 14=00 15=00 21=49 "
        "24=49 02=18 6A=28",
        "3D=00 3E=00 3F=01 38=0D 39=AC 1C=00 10=00 11=00 12=00 13=00 14=00 15=00 6A=FF "
        "69=01 0D=07 35=00 36=0A 37=CD 20=22 25=00 26=0D 27=C3 C5=00 C6=00 C7=00 C8=00 "
        "C9=00 CA=00 BD=00 BE=07"};
    for (const auto* batch : windows)
        check(contains_batch(scan.sim.log, batch), "100-dpi batch differs from Windows");
    // Observed: the preliminary lines and AFE procedure are the 300-dpi ones.
    const auto prefix_end = [](const std::vector<std::string>& log) {
        return std::find(log.begin(), log.end(), "W 03=00") - log.begin();
    };
    const auto end100 = prefix_end(scan.sim.log);
    check(end100 == prefix_end(full.sim.log) &&
          std::equal(scan.sim.log.begin(), scan.sim.log.begin() + end100, full.sim.log.begin()),
          "100-dpi preliminary traffic differs from the 300-dpi run");
    check(occurrences(scan.sim.log, "READ 163200") == 1 &&
          occurrences(scan.sim.log, "READ 244800") == 1,
          "100-dpi dark/bright reads are not 850 x 6 x 32 / 48 bytes");
    unsigned shade = 0, slow = 0;
    const auto main_curve = motor_curve_bytes(motor_curve(MotorCurveKind::SLOW, 437), 1024);
    const auto bright_curve = motor_curve_bytes(motor_curve(MotorCurveKind::SLOW, 875), 1024);
    bool bright_seen = false;
    for (const auto& upload : scan.sim.uploads) {
        if (upload.address == 0x10014000) {
            ++shade;
            check(upload.logical_bytes == 10360 && upload.bytes.size() == 10752,
                  "100-dpi shading has wrong logical or padded size (Windows: 10360)");
        }
        if (upload.address == 0x10000000 && upload.logical_bytes == 2048) {
            ++slow;
            bright_seen = bright_seen || upload.bytes == bright_curve;
            check(upload.bytes == main_curve || upload.bytes == bright_curve,
                  "100-dpi scan curve is neither the 437 nor the 875 cap");
        }
    }
    check(shade == 2 && slow == 3 && bright_seen,
          "100-dpi shading or scan-curve upload count differs");
    check(scan.journal.events == full.journal.events, "100-dpi journal differs from 300 dpi");

    Run gray = Run::gray();
    gray.area = ScanProfile::FULL_PLATEN_100;
    gray.go();
    check(gray.result.disposition == ScanDisposition::COMPLETE && !gray.port_failed &&
          gray.output.bytes.size() == 2984350 && gray.sim.position == 0,
          "100-dpi gray scan did not complete with 850 x 3511 bytes");
    // Derived: the gray feed 48 steps further (370 = 8 x 46 + 2), gray main.
    check(occurrences(gray.sim.log, "W 6a=2e") == 1 && occurrences(gray.sim.log, "W f8=23") == 1 &&
          contains_batch(gray.sim.log, "35=00 36=1F 37=99 20=0C 25=00 26=0D 27=B7"),
          "100-dpi gray positioning or main bytes differ");
    Run stuck;
    stuck.area = ScanProfile::FULL_PLATEN_100;
    stuck.sim.fail_upload_after = 6;
    stuck.go();
    check(stuck.result.disposition != ScanDisposition::COMPLETE &&
          occurrences(stuck.journal.events, "MAIN_SCAN_SENT") == 0,
          "100-dpi upload failure incorrectly started the main image");
}

// Full platen at 600 dpi. Expected batches: observed (USB, Windows
// full-platen RGB 600 dpi, 2026-11-20), pair for pair; the
// main batch without its leading REG02=0x30, sent alone by the port. The
// gray bytes are derived (docs/HARDWARE.md, "Resolutions").
void dpi600() {
    Run scan;
    scan.area = ScanProfile::FULL_PLATEN_600;
    scan.go();
    check(scan.result.disposition == ScanDisposition::COMPLETE && !scan.port_failed &&
          scan.sim.hazards.empty() && scan.sim.position == 0 && scan.moves == 10,
          "600-dpi RGB scan did not complete at HOME");
    check(scan.output.bytes.size() == 107788500, "600-dpi RGB frame is not 5100 x 7045 x 3");
    for (const auto i : {0u, 15299u, 15300u, 107788499u})
        check(scan.output.bytes[i] == Gl845Sim::image_byte(i), "600-dpi bytes were changed");
    const char* const windows[] = {
        "02=00 3D=00 3E=00 3F=01 38=15 39=7C 1C=00 10=00 11=00 12=00 13=00 14=00 15=00 "
        "2C=04 2D=B0 34=14 30=00 31=14 32=02 33=14 04=62 01=02 05=40 1F=00 22=01 23=01 "
        "1E=10 21=01 69=01 0D=04 25=00 26=00",
        "27=01 35=00 36=0A 37=E3 20=03",
        "01=02 04=62 05=40 3D=00 3E=00 3F=01 22=01 23=01 2C=04 2D=B0 02=00 1F=00 1E=10 "
        "21=01 69=01 34=14 30=00 31=14 32=14 33=5E 25=00 26=00 27=01 35=00 36=0F 37=75 20=17",
        "01=02 04=62 05=40 3D=00 3E=00 3F=01 22=01 23=01 02=00 34=14 30=00 31=72 32=14 "
        "33=5E 2C=04 2D=B0 1F=01 1E=13 69=01 0D=07 21=01 25=00 26=00 27=20 35=00 36=0F "
        "37=5E 20=17",
        "01=22 04=62 05=40 3D=00 3E=00 3F=01 22=01 23=01 34=14 30=00 31=72 32=14 33=5E "
        "2C=04 2D=B0 02=10 1F=00 1E=13 69=01 0D=07 1C=00 38=15 39=7C 10=00 11=00 12=00 "
        "13=00 14=00 15=00 21=02 24=02 35=00",
        "36=0F 37=5E 20=3C 25=00 26=00 27=30",
        "01=22 04=22 05=48 3D=00 3E=00 3F=06 22=FF 23=FF 1C=00 38=15 39=7C 34=14 30=00 "
        "31=72 32=14 33=5E 2C=04 2D=B0 1E=10 10=00 11=00 12=00 13=00 14=00 15=00 21=0B "
        "24=0B 02=18 6A=51",
        "3D=00 3E=00 3F=01 38=15 39=7C 1C=00 10=00 11=00 12=00 13=00 14=00 15=00 6A=FF "
        "69=01 0D=07 35=00 36=0C 37=E0 20=AA 25=00 26=1B 27=85 C5=00 C6=00 C7=00 C8=00 "
        "C9=00 CA=00 BD=00 BE=07"};
    for (const auto* batch : windows)
        check(contains_batch(scan.sim.log, batch), "600-dpi batch differs from Windows");
    // Observed session values of the 600-dpi motor profile, written once
    // before any motion: FWDSTEP/BWDSTEP, GPIO latch, driver Vref, GPIO.
    check(contains_batch(scan.sim.log, "02=78 03=10 22=FF 23=FF 6C=2D 80=FA A6=8C A8=09"),
          "600-dpi powered session batch differs");
    check(scan.sim.regs[0x80] == 0xfa && scan.sim.regs[0xa6] == 0x8c &&
          scan.sim.regs[0xa8] == 0x09, "600-dpi motor-driver state not kept until rest");
    check(occurrences(scan.sim.log, "READ 31164") == 1 &&
          occurrences(scan.sim.log, "READ 979200") == 1 &&
          occurrences(scan.sim.log, "READ 1468800") == 1,
          "600-dpi calibration reads are not 5194 x 6 and 5100 x 6 x 32 / 48 bytes");
    unsigned shade = 0, slow = 0;
    const auto main_curve = motor_curve_bytes(motor_curve(MotorCurveKind::SLOW, 1375), 1024);
    const auto bright_curve = motor_curve_bytes(motor_curve(MotorCurveKind::SLOW, 5500), 1024);
    for (const auto& upload : scan.sim.uploads) {
        if (upload.address == 0x10014000) {
            ++shade;
            check(upload.logical_bytes == 62168 && upload.bytes.size() == 62464,
                  "600-dpi shading has wrong logical or padded size (Windows: 62168)");
        }
        if (upload.address == 0x10000000 && upload.logical_bytes == 2048) {
            ++slow;
            check(upload.bytes == main_curve || upload.bytes == bright_curve,
                  "600-dpi scan curve is neither the 1375 nor the 5500 cap");
        }
        if (upload.address == 0x10000000 && upload.logical_bytes == 4)
            check(upload.bytes[0] == 0x7c && upload.bytes[1] == 0x15,
                  "600-dpi stationary table is not the 5500 line period");
    }
    check(shade == 2 && slow == 3, "600-dpi shading or scan-curve upload count differs");
    Run full;
    full.go();
    check(scan.journal.events == full.journal.events, "600-dpi journal differs from 300 dpi");

    Run gray = Run::gray();
    gray.area = ScanProfile::FULL_PLATEN_600;
    gray.go();
    check(gray.result.disposition == ScanDisposition::COMPLETE && !gray.port_failed &&
          gray.output.bytes.size() == 35807100 && gray.sim.position == 0,
          "600-dpi gray scan did not complete with 5100 x 7021 bytes");
    // Derived: the gray feed 48 steps further (702 = 8 x 87 + 6), gray main.
    check(occurrences(gray.sim.log, "W 6a=57") == 1 && occurrences(gray.sim.log, "W f8=23") == 1 &&
          contains_batch(gray.sim.log, "35=00 36=21 37=AC 20=39 25=00 26=1B 27=6D"),
          "600-dpi gray positioning or main bytes differ");
    Run stuck;
    stuck.area = ScanProfile::FULL_PLATEN_600;
    stuck.sim.feed_never_ends = true;
    stuck.go();
    check(stuck.result.disposition != ScanDisposition::COMPLETE &&
          occurrences(stuck.journal.events, "MAIN_SCAN_SENT") == 0,
          "600-dpi feed timeout incorrectly started the main image");
    // The 600-dpi motor-driver Vref, line period and FWDSTEP are verified
    // before the first motion: an ignored write stops the scan with the
    // carriage never moved.
    for (const int reg : {0x80, 0x38, 0x22}) {
        Run ignored;
        ignored.area = ScanProfile::FULL_PLATEN_600;
        ignored.sim.ignore_writes_to = reg;
        ignored.go();
        check(ignored.result.disposition != ScanDisposition::COMPLETE &&
              ignored.moves == 0 && ignored.sim.position == 0 &&
              occurrences(ignored.journal.events, "CAL_FEED_SENT") == 0,
              "600-dpi session register not verified before motion");
    }
    Run failed_table;
    failed_table.area = ScanProfile::FULL_PLATEN_600;
    failed_table.sim.fail_upload_after = 6;
    failed_table.go();
    check(failed_table.result.disposition != ScanDisposition::COMPLETE &&
          occurrences(failed_table.journal.events, "MAIN_SCAN_SENT") == 0,
          "600-dpi upload failure incorrectly started the main image");
}

void errors() {
    Run bad;
    bad.sim.feed_never_ends = true;
    bad.go();
    check(bad.result.disposition != ScanDisposition::COMPLETE &&
          occurrences(bad.journal.events, "MAIN_SCAN_SENT") == 0,
          "Full-area feed timeout incorrectly started the main image");
    Run failed_table;
    failed_table.sim.fail_upload_after = 6;
    failed_table.go();
    check(failed_table.result.disposition != ScanDisposition::COMPLETE &&
          occurrences(failed_table.journal.events, "MAIN_SCAN_SENT") == 0,
          "Full-area shading/upload failure incorrectly started main image");
}

// Complete standard stages against the synthetic device, including the
// full-frame 1200-dpi limits. This is not a model of real motor mechanics.
void dpi1200() {
    const auto area = ScanProfile::FULL_PLATEN_1200;
    for (const auto mode : {MainStartMode::RGB, MainStartMode::GRAY}) {
        Run scan;
        scan.area = area;
        scan.image = scan.port_image = mode;
        const bool gray = mode == MainStartMode::GRAY;
        const std::size_t bytes = gray ? 143259000u : 431245800u;
        scan.output.bytes.reserve(bytes);
        scan.go();
        if (scan.result.disposition != ScanDisposition::COMPLETE)
            std::fprintf(stderr, "1200-dpi failure: %s, phase %d, moves %u\n",
                         scan.port_reason.c_str(), int(scan.result.last_phase), scan.moves);
        check(scan.result.disposition == ScanDisposition::COMPLETE && !scan.port_failed &&
              scan.sim.hazards.empty() && scan.sim.position == 0 && scan.moves == 10,
              "1200-dpi full-platen scan did not complete at HOME");
        check(scan.output.bytes.size() == bytes, "1200-dpi raw size differs");
        for (const auto i : {std::size_t(0), bytes / 2, bytes - 1})
            check(scan.output.bytes[i] == Gl845Sim::image_byte(i), "1200-dpi raw byte differs");
        check(occurrences(scan.journal.events, "SCAN_RESTED") == 1 &&
              occurrences(scan.journal.events, "MAIN_SCAN_SENT") == 1,
              "1200-dpi journal does not close");
        check(contains_batch(scan.sim.log, "02=78 03=10 22=80 23=80 6C=2D 6D=00 80=FA A8=09"),
              "Speed1 powered batch differs");
        const auto& moves = scan.sim.regs_at_move;
        check(moves.size() == 10 && moves[0][0x3f] == 0xa0 &&
              moves[0][0x6a] == 0xff, "1200-dpi calibration feed differs");
        check(moves[3][0x32] == 0x28 && moves[3][0x33] == 0xa8 &&
              moves[3][0x20] == 0x1f, "1200-dpi wide preliminary window differs");
        const auto maxwd = [](const std::array<std::uint8_t, 256>& r) {
            return static_cast<unsigned>(r[0x36]) << 8 | r[0x37];
        };
        for (unsigned i : {1u, 2u})
            check(maxwd(moves[i]) == (gray ? 0x0be3u : 0x0ae3u),
                  "1200-dpi narrow preliminary MAXWD differs");
        for (unsigned i : {3u, 4u, 5u})
            check(maxwd(moves[i]) == (gray ? 0x28d2u : 0x1488u),
                  "1200-dpi wide preliminary MAXWD differs");
        check(moves[6][0x20] == 0x1e && moves[7][0x20] == 0x35 &&
              maxwd(moves[6]) == (gray ? 0x2845u : 0x1459u) &&
              maxwd(moves[7]) == (gray ? 0x2845u : 0x1459u) &&
              moves[7][0x21] == 1 && moves[7][0x24] == 1 &&
              moves[7][0x1e] == 0x13 && moves[7][0x02] == 0x10,
              "1200-dpi dark/bright snapshot differs");
        check(moves[8][0x6a] == (gray ? 0x5c : 0x57) &&
              moves[8][0x3f] == (gray ? 6 : 2) &&
              moves[9][0x21] == (gray ? 2 : 1) && moves[9][0x24] == (gray ? 2 : 1) &&
              moves[9][0x1e] == (gray ? 0x10 : 0x11) &&
              moves[9][0x20] == (gray ? 90 : 245) &&
              maxwd(moves[9]) == (gray ? 0x242au : 0x0f5eu) &&
              moves[9][0xf8] == (gray ? 0x23 : 0x05),
              "1200-dpi positioning or main profile differs");
        check(occurrences(scan.sim.log, "READ 62328") == 1 &&
              occurrences(scan.sim.log, "READ 1958400") == 1 &&
              occurrences(scan.sim.log, "READ 2937600") == 1,
              "1200-dpi calibration byte counts differ");
        unsigned shade = 0;
        for (const auto& upload : scan.sim.uploads) {
            if (upload.address == 0x10014000) {
                ++shade;
                check(upload.logical_bytes == 124336 && upload.bytes.size() == 124416,
                      "1200-dpi shading count differs");
            }
        }
        check(shade == 2, "Missing 1200-dpi shading");
    }
    Run bad_threshold;
    bad_threshold.area = area;
    bad_threshold.image = bad_threshold.port_image = MainStartMode::GRAY;
    bad_threshold.sim.ignore_writes_to = 0x36;
    bad_threshold.go();
    check(bad_threshold.result.disposition != ScanDisposition::COMPLETE &&
          bad_threshold.moves == 1 && !bad_threshold.journal.has("MAIN_SCAN_SENT"),
          "1200-dpi gray preliminary MAXWD mismatch did not block calibration");
    for (const int reg : {0x80, 0x5a, 0x52}) {
        Run ignored;
        ignored.area = area;
        ignored.sim.ignore_writes_to = reg;
        ignored.go();
        check(ignored.result.disposition != ScanDisposition::COMPLETE &&
              !ignored.moves && !ignored.journal.has("CAL_FEED_SENT"),
              "1200-dpi Speed1 readback did not block movement");
    }
    // Synthetic case: a completion ending on a 511-byte packet leaves the
    // stream misaligned; the follow-up request fails closed, as at every
    // resolution (the transfer-size rule is no longer profile-specific).
    Run short_read;
    short_read.area = area;
    short_read.sim.first_main_bulk_fault = 1;
    short_read.go();
    check(short_read.result.disposition == ScanDisposition::RECOVERY_REQUIRED &&
          !short_read.journal.has("SCAN_RESTED"), "1200-dpi malformed short transfer accepted");
}

// Software policy, every profile: a well-formed short completion (whole
// 512-byte packets) is kept and the remainder requested; the declared
// totals are still required. Synthetic cases, not a USB observation.
void aligned_short_transfers() {
    for (const auto area : {ScanProfile::FULL_PLATEN_300, ScanProfile::FULL_PLATEN_1200}) {
        for (const bool calibration : {false, true}) {
            Run run;
            run.area = area;
            // Index 4: the first 65536-byte block of the dark read.
            if (calibration) run.sim.aligned_short_calibration_at = 4;
            else run.sim.aligned_short_main_at = 0;
            run.go();
            const std::size_t bytes = area == ScanProfile::FULL_PLATEN_1200 ? 431245800u
                                                                             : 26950950u;
            check(run.result.disposition == ScanDisposition::COMPLETE && !run.port_failed &&
                  run.journal.has("SCAN_RESTED") && run.sim.hazards.empty() &&
                  run.output.bytes.size() == bytes &&
                  (calibration ? run.sim.aligned_short_calibration_at
                               : run.sim.aligned_short_main_at) == -1,
                  "Well-formed short transfer not completed by the remainder request");
            for (const auto i : {std::size_t(0), std::size_t(65535), std::size_t(65536),
                                 bytes - 1})
                check(run.output.bytes[i] == Gl845Sim::image_byte(i),
                      "Short transfer reassembly changed the raw frame");
        }
    }
}

// Rested-session classifier on the register image left by each standard
// profile (synthetic device after a complete scan): every whole tuple is
// recognized, every mixed tuple refused before any write.
void set_reg(e1core::Snapshot& snap, std::uint8_t address, std::uint8_t value) {
    for (std::size_t i = 0; i < e1core::kBaselineRegisters.size(); ++i)
        if (e1core::kBaselineRegisters[i] == address) { snap.values[i] = value; return; }
    throw std::logic_error("Register absent from snapshot");
}

e1core::Snapshot rested_snapshot(const Gl845Sim& sim) {
    e1core::Snapshot snap;
    for (std::size_t i = 0; i < e1core::kBaselineRegisters.size(); ++i)
        snap.values[i] = sim.regs[e1core::kBaselineRegisters[i]];
    // Observed (USB/Linux): rested HOME/idle status after a completed scan.
    set_reg(snap, 0x40, 0xf0);
    set_reg(snap, 0x41, 0xd8);
    return snap;
}

void rested_classifier() {
    struct Case { ScanProfile area; MainStartMode mode; };
    for (const auto item : {Case{ScanProfile::FULL_PLATEN_300, MainStartMode::RGB},
                            Case{ScanProfile::FULL_PLATEN_600, MainStartMode::GRAY},
                            Case{ScanProfile::FULL_PLATEN_1200, MainStartMode::RGB},
                            Case{ScanProfile::FULL_PLATEN_1200, MainStartMode::GRAY}}) {
        Run run;
        run.area = item.area;
        run.image = run.port_image = item.mode;
        run.go();
        check(run.result.disposition == ScanDisposition::COMPLETE, "classifier fixture scan failed");
        const auto snap = rested_snapshot(run.sim);
        check(e1core::matches_rested_session(snap, e1core::RestedEnd::COMPLETED) &&
              e1core::matches_rested_session(snap, e1core::RestedEnd::CANCELLED),
              "standard rested state not recognized");
        if (item.area != ScanProfile::FULL_PLATEN_1200) continue;
        // Observed Speed1 tuple: REG80=FA, REG18=01, LPERIOD 0x2AF8.
        check(snap.get(0x80) == 0xfa && snap.get(0x18) == 0x01 &&
              snap.get(0x38) == 0x2a && snap.get(0x39) == 0xf8, "Speed1 rest tuple differs");
        const std::array<std::array<std::uint8_t, 3>, 6> mixes{{
            {{0x18, 0x10, 0}},  // E1 clock with Speed1 Vref: read as 600, wrong period
            {{0x18, 0x13, 0}},  // 300-dpi clock
            {{0x80, 0xff, 0}},  // E1 Vref with Speed1 clock
            {{0x38, 0x15, 0}},  // half of the 600-dpi period
            {{0x39, 0x7c, 0}},  // other half
            {{0x38, 0x0d, 1}},  // 300-dpi period pair with Speed1 Vref
        }};
        for (const auto& mix : mixes) {
            auto mixed = snap;
            set_reg(mixed, mix[0], mix[1]);
            if (mix[2]) set_reg(mixed, 0x39, 0xac);
            check(!e1core::matches_rested_session(mixed, e1core::RestedEnd::COMPLETED) &&
                  !e1core::matches_rested_session(mixed, e1core::RestedEnd::CANCELLED),
                  "mixed rested state accepted");
        }
    }
}
} // namespace

int main() {
    try {
        complete();
        errors();
        gray();
        gray_refusals();
        dpi150();
        dpi600();
        dpi100();
        dpi1200();
        aligned_short_transfers();
        rested_classifier();
        std::puts("OPTICBOOK4800_FULL_RGB_PATH_OFFLINE_OK");
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "FULL_RGB_PATH_TEST_FAILURE: %s\n", e.what());
        return 1;
    }
}
