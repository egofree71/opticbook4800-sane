// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Stage-order and refusal regressions for the bounded RGB USB port.
 *
 * Synthetic GL845 transport only: no scanner handle, libusb, motion,
 * physical USB or private trace. The complete path is exercised by
 * scan_path.cpp; this file targets the port's own interlocks.
 */
#include "gl845_scan_sim.h"
#include "scan_plan_fixture.h"
#include "usb_transcript.h"

#include "../../sane/backend/opticbook4800/opticbook4800_afe_feedback.h"
#include "../../sane/backend/opticbook4800/opticbook4800_scan_session_reference.h"

#include <cstdio>
#include <functional>

using namespace gl845sim;

namespace {

struct NoFeedback final : AfeFeedbackPolicy {
    bool select_initial_words(std::vector<AfeReferenceWord>&) override { return false; }
    bool select_feedback_words(unsigned, const std::vector<std::uint8_t>&,
                               std::vector<AfeReferenceWord>&) override { return false; }
    bool select_dark_words(std::vector<AfeReferenceWord>&) override { return false; }
    bool select_bright_words(std::vector<AfeReferenceWord>&) override { return false; }
};

/** Timing and sensor batches: everything allowed before the motor boundary. */
void stage_safe_setup(Gl845Sim& sim, BoundedScanUsbPort& port)
{
    ScanSetup setup(port, port);
    NoFeedback feedback;
    ScanOwner owner(port, setup, feedback, captured_rgb_plan());
    check(owner.verify_or_prepare_idle_e1(), "Synthetic E1 check failed");
    check(setup.prepare_timing(), "Timing staging failed");
    check(owner.configure_sensor_afe_buffers(), "Sensor staging failed");
    check(sim.control_outs == 4 && sim.moves == 0 && sim.powered_writes == 0 &&
          sim.uploads.empty(), "Pre-motion staging wrote more than four batches");
}

bool afe_word(BoundedScanUsbPort& port, unsigned address, unsigned value)
{
    const std::uint8_t packet[6]{0x51, static_cast<std::uint8_t>(address), 0x3a,
                                 static_cast<std::uint8_t>(value >> 8), 0x3b,
                                 static_cast<std::uint8_t>(value)};
    return port.send_afe_batch(packet, 6, 2000) == 6;
}

void stage_preliminary(Gl845Sim& sim, BoundedScanUsbPort& port)
{
    stage_safe_setup(sim, port);
    check(port.enter_powered_calibration_session(), "Power staging failed");
    // Independent captured initial AFE words; feedback is immaterial to
    // these protocol-order tests over the deterministic simulator.
    const unsigned words[]{0x070, 0x080, 0, 0, 0, 0, 0, 0};
    for (unsigned i = 0; i < 8; ++i)
        check(afe_word(port, i, words[i]), "Initial AFE word refused");
    check(port.feed_to_calibration_position() &&
          port.enter_calibration_controls(ScanCalibrationControls::PRELIMINARY),
          "Preliminary stage refused");
}

// Independent capture expectations (HARDWARE.md): eight initial words
// and at most 41 writes in a fresh session. Malformed framing must be
// refused without touching storage beyond the supplied length or doing I/O.
void test_afe_admission()
{
    for (unsigned variant = 0; variant < 12; ++variant) {
        Gl845Sim sim;
        opticbook4800_test::UsbTranscript<ScanUsbTransactions> usb(sim);
        MemoryJournal journal;
        BoundedScanUsbPort port(usb, journal, captured_rgb_plan());
        stage_safe_setup(sim, port);
        check(port.enter_powered_calibration_session(), "Power staging failed");
        std::uint8_t packet[6]{0x51, 0, 0x3a, 0, 0x3b, 0x70};
        const std::uint8_t short_packet[1]{0x51};
        const std::uint8_t* pairs = packet;
        unsigned length = 6, timeout = 2000;
        switch (variant) {
        case 0: pairs = nullptr; break;
        case 1: pairs = short_packet; length = 1; break;
        case 2: pairs = short_packet; timeout = 0; break;
        case 3: packet[0] = 0x50; break;
        case 4: packet[1] = 8; break;
        case 5: packet[2] = 0x39; break;
        case 6: packet[3] = 2; break;
        case 7: packet[4] = 0x3c; break;
        case 8: packet[1] = 1; break;
        case 9: packet[5] = 0x71; break;
        case 10: timeout = 10001; break;
        case 11: {
            const unsigned initial[]{0x070, 0x080, 0, 0, 0, 0, 0, 0};
            for (unsigned i = 0; i < 8; ++i)
                check(afe_word(port, i, initial[i]), "Initial AFE refused");
            // A ninth word at powered HOME must not replace an initial word.
            break;
        }
        }
        const auto calls = usb.calls();
        const auto events = journal.events;
        check(port.send_afe_batch(pairs, length, timeout) == -1 &&
              port.failed() && usb.calls() == calls && journal.events == events,
              "Invalid AFE command reached USB or the journal");
    }

    Gl845Sim sim;
    opticbook4800_test::UsbTranscript<ScanUsbTransactions> usb(sim);
    MemoryJournal journal;
    BoundedScanUsbPort port(usb, journal, captured_rgb_plan());
    stage_preliminary(sim, port);
    for (unsigned i = 8; i < 41; ++i)
        check(afe_word(port, 2, 0x20), "Word within calibration budget refused");
    const auto calls = usb.calls();
    const auto events = journal.events;
    check(!afe_word(port, 2, 0x20) && port.failed() &&
          usb.calls() == calls && journal.events == events,
          "AFE word past calibration budget reached USB");
}

/** Refuse duplicate, early and out-of-order control changes at every
 * line milestone, including a partial read, without any further I/O.
 */
void test_calibration_substate_refusals()
{
    const std::uint8_t header[8]{0, 0, 0, 0x10, 0, 0x0c, 0, 0};
    for (unsigned milestone = 0; milestone < 8; ++milestone) {
        Gl845Sim sim;
        opticbook4800_test::UsbTranscript<ScanUsbTransactions> usb(sim);
        MemoryJournal journal;
        BoundedScanUsbPort port(usb, journal, captured_rgb_plan());
        stage_preliminary(sim, port);
        if (milestone >= 1) check(port.prepare_calibration_line(0), "Prepare refused");
        if (milestone >= 2) check(port.write_reg01(0x03), "Enable refused");
        if (milestone >= 3) check(port.write_reg0f_one(), "Start refused");
        if (milestone >= 4)
            check(port.send_calibration_read(header, 8, 2000) == 8, "Header refused");
        std::vector<std::uint8_t> data(3072);
        if (milestone >= 5)
            check(port.receive_calibration(data.data(), 512, 2000).bytes == 512, "Partial read refused");
        if (milestone >= 6)
            check(port.receive_calibration(data.data() + 512, 2560, 2000).bytes == 2560, "Final read refused");
        if (milestone >= 7) check(port.write_reg01(0x02), "Clear refused");
        const auto calls = usb.calls();
        const auto events = journal.events;
        bool accepted = false;
        switch (milestone) {
        case 0: accepted = port.write_reg01(0x03); break;
        case 1: accepted = port.write_reg0f_one(); break;
        case 2: accepted = port.write_reg01(0x03); break;
        case 3: accepted = port.write_reg0f_one(); break;
        case 4: accepted = port.send_calibration_read(header, 8, 2000) == 8; break;
        case 5: accepted = port.write_reg01(0x02); break;
        case 6: accepted = port.prepare_calibration_line(1); break;
        case 7: accepted = port.write_reg01(0x02); break;
        }
        check(!accepted && port.failed() && usb.calls() == calls && journal.events == events,
              "Invalid calibration transition was not fail-closed");
    }
}

/** Shading has a distinct header -> payload -> completion sequence. */
void test_shading_substate_refusals()
{
    // Captured crop: 16,352 logical bytes at 0x10014000, 16,384 padded.
    const std::uint8_t header[8]{0, 0x40, 1, 0x10, 0xe0, 0x3f, 0, 0};
    const std::vector<std::uint8_t> table(16384, 0);
    for (unsigned milestone = 0; milestone < 6; ++milestone) {
        Gl845Sim sim;
        opticbook4800_test::UsbTranscript<ScanUsbTransactions> usb(sim);
        MemoryJournal journal;
        BoundedScanUsbPort port(usb, journal, captured_rgb_plan());
        stage_preliminary(sim, port);
        for (unsigned step = 0; step < 5; ++step) {
            check(port.prepare_calibration_line(step) && port.write_reg01(0x03) &&
                  port.write_reg0f_one(), "Preliminary start refused");
            CalibrationUsbReadSource source(port, CalibrationReadStage::PRELIMINARY_ONE_LINE,
                                            step == 2 ? 2597u : 512u);
            std::vector<std::uint8_t> samples;
            check(source.arm() && read_calibration_samples(source, samples) &&
                  port.write_reg01(0x02), "Preliminary read/clear refused");
        }
        check(port.enter_calibration_controls(ScanCalibrationControls::DARK) &&
              port.write_reg01(0x03) && port.write_reg0f_one(), "Dark start refused");
        CalibrationUsbReadSource source(port, CalibrationReadStage::DARK, 1342);
        std::vector<std::uint8_t> dark;
        check(source.arm() && read_calibration_samples(source, dark), "Dark read refused");
        if (milestone >= 1) check(port.write_reg01(0x02), "Dark clear refused");
        if (milestone >= 2)
            check(port.send_shading_header(header, 8, 2000) == 8, "Shading header refused");
        if (milestone >= 4)
            check(port.send_shading_bulk(table.data(), table.size(), 2000) ==
                  static_cast<int>(table.size()), "Shading bulk refused");
        std::uint8_t status = 0;
        if (milestone == 5) {
            for (int i = 0; i < 5; ++i) {
                check(port.read_upload_status(status), "Completion poll refused");
                if (status == 0x02) break;
                if (i < 4) port.pause_ms(2);
            }
            check(status == 0x02, "Completion absent");
        }
        const auto calls = usb.calls();
        const auto events = journal.events;
        bool accepted = false;
        switch (milestone) {
        case 0: accepted = port.send_shading_header(header, 8, 2000) == 8; break;
        case 1: accepted = port.send_shading_bulk(table.data(), table.size(), 2000) > 0; break;
        case 2: accepted = port.send_shading_header(header, 8, 2000) == 8; break;
        case 3: accepted = port.read_upload_status(status); break;
        case 4: accepted = port.send_shading_bulk(table.data(), table.size(), 2000) > 0; break;
        case 5: accepted = port.read_upload_status(status); break;
        }
        check(!accepted && port.failed() && usb.calls() == calls && journal.events == events,
              "Invalid shading transition was not fail-closed");
    }
}

void test_out_of_order_operations()
{
    // From a fresh port, and again after the pre-motion staging, every
    // later operation is refused before any transfer and poisons the port.
    using Operation = std::function<bool(BoundedScanUsbPort&)>;
    const std::uint8_t read[8]{0, 0, 0, 0x10, 0x00, 0x0c, 0, 0};
    const std::uint8_t image[8]{0, 0, 0, 0x10, 0x30, 0x49, 0x7f, 0};
    const Operation operations[] = {
        [](BoundedScanUsbPort& p) { return p.feed_to_calibration_position(); },
        [](BoundedScanUsbPort& p) {
            return p.enter_calibration_controls(ScanCalibrationControls::PRELIMINARY); },
        [](BoundedScanUsbPort& p) {
            return p.enter_calibration_controls(ScanCalibrationControls::DARK); },
        [](BoundedScanUsbPort& p) {
            return p.enter_calibration_controls(ScanCalibrationControls::BRIGHT); },
        [](BoundedScanUsbPort& p) { return p.prepare_calibration_line(0); },
        [](BoundedScanUsbPort& p) { return p.position_calibrated_head(); },
        [](BoundedScanUsbPort& p) { return p.stage_main_image_registers(); },
        [](BoundedScanUsbPort& p) { return p.trigger_main_image(); },
        [](BoundedScanUsbPort& p) { return p.clear_main_scan_enable(); },
        [](BoundedScanUsbPort& p) { return p.await_passive_home_idle(); },
        [](BoundedScanUsbPort& p) { return p.rest_after_home(); },
        [](BoundedScanUsbPort& p) { return p.write_reg0f_one(); },
        [](BoundedScanUsbPort& p) { return p.write_reg01(0x03); },
        [](BoundedScanUsbPort& p) { return p.write_reg01(0x23); },
        [](BoundedScanUsbPort& p) { return p.write_reg01(0x02); },
        [&read](BoundedScanUsbPort& p) {
            return p.send_calibration_read(read, 8, 2000) == 8; },
        [&image](BoundedScanUsbPort& p) {
            return p.send_image_read(image, 8, 2000) == 8; },
        [&read](BoundedScanUsbPort& p) {
            return p.send_shading_header(read, 8, 2000) == 8; },
        [](BoundedScanUsbPort& p) { return afe_word(p, 5, 0x080); },
    };
    for (const auto& operation : operations) {
        for (unsigned staged = 0; staged < 2; ++staged) {
            Gl845Sim sim;
            MemoryJournal journal;
            BoundedScanUsbPort port(sim, journal, captured_rgb_plan());
            if (staged) stage_safe_setup(sim, port);
            const unsigned sent = sim.control_outs;
            check(!operation(port) && port.failed(), "Out-of-order operation accepted");
            check(sim.control_outs == sent && sim.moves == 0 && sim.uploads.empty() &&
                  sim.powered_writes == 0 && journal.events.empty(),
                  "Refused operation reached the transport or the journal");
            std::uint8_t value = 99;
            check(!port.read_register(0x01, value) && value == 0,
                  "Poisoned port allowed another read");
        }
    }
}

void test_powered_preflight()
{
    {
        // The legacy E1 had the right visible motor registers but RFHSET=0.
        Gl845Sim sim;
        sim.regs[0xa2] = 0x00;
        MemoryJournal journal;
        BoundedScanUsbPort port(sim, journal, captured_rgb_plan());
        ScanSetup setup(port, port);
        NoFeedback feedback;
        ScanOwner owner(port, setup, feedback, captured_rgb_plan());
        check(!owner.verify_or_prepare_idle_e1() && sim.control_outs == 0 &&
              journal.events.empty(),
              "Legacy SDRAM initialization accepted by RGB owner");
    }
    {
        Gl845Sim sim;
        MemoryJournal journal;
        BoundedScanUsbPort port(sim, journal, captured_rgb_plan());
        check(!port.inspect_powered_calibration_preflight() && port.failed() &&
              sim.control_outs == 0, "Preflight without staging accepted");
    }
    {
        // Datasheet: REG6C reads pin levels, which need not equal the
        // Windows or E1 output-latch values. They are not compared.
        Gl845Sim sim;
        MemoryJournal journal;
        BoundedScanUsbPort port(sim, journal, captured_rgb_plan());
        stage_safe_setup(sim, port);
        sim.pin_levels = 0x21;
        const unsigned sent = sim.control_outs;
        check(port.inspect_powered_calibration_preflight() && !port.failed() &&
              sim.control_outs == sent, "Read-only preflight wrote or rejected pins");
        // The powered boundary: journal first, then exactly five pairs.
        check(port.enter_powered_calibration_session() && !port.failed(),
              "Powered session refused from a verified state");
        check(journal.events.size() == 1 && journal.events[0] == "SESSION_POWERED" &&
              sim.control_outs == sent + 1 && sim.regs[0x02] == 0x78 &&
              sim.regs[0x03] == 0x10 && sim.regs[0x22] == 0x80 &&
              sim.regs[0x23] == 0x80 && sim.regs[0x6c] == 0x01 && sim.moves == 0,
              "Powered session batch differs");
        // The staged batches and these five pairs together give exactly
        // the logical register state of the Windows session block.
        for (const auto& entry : make_windows300_rgb_session_reference(kE1RegisterProfile))
            check(sim.regs[entry.address] == entry.value,
                  "Register differs from the Windows session reference");
        check(!port.enter_powered_calibration_session() && port.failed() &&
              sim.control_outs == sent + 1, "Second powered transition accepted");
    }
    // Every pre-power mismatch latches before any OUT request or record.
    for (unsigned variant = 0; variant < 9; ++variant) {
        Gl845Sim sim;
        MemoryJournal journal;
        BoundedScanUsbPort port(sim, journal, captured_rgb_plan());
        stage_safe_setup(sim, port);
        if (variant == 0) sim.regs[0x22] = 0x80;
        if (variant == 1) sim.regs[0x6e] = 0x00;
        if (variant == 2) sim.regs[0x52] ^= 1;
        if (variant == 3) sim.position = 40;           // HOME not reported.
        if (variant == 4) sim.bad_marker = true;
        if (variant == 5) sim.regs[0xab] = 0x01;
        if (variant == 6) sim.regs[0x02] = 0x58;       // Phases already powered.
        if (variant == 7) sim.regs[0x03] = 0x10;       // Lamp already on.
        if (variant == 8) sim.regs[0xa2] = 0x00;       // Legacy E1 refresh state.
        const unsigned sent = sim.control_outs;
        check(!port.enter_powered_calibration_session() && port.failed() &&
              sim.control_outs == sent && journal.events.empty(),
              "Corrupt pre-power state reached the motor boundary");
    }
    {
        // Without a durable record the session is not powered.
        Gl845Sim sim;
        MemoryJournal journal;
        journal.refuse = "SESSION_POWERED";
        BoundedScanUsbPort port(sim, journal, captured_rgb_plan());
        stage_safe_setup(sim, port);
        const unsigned sent = sim.control_outs;
        check(!port.enter_powered_calibration_session() && port.failed() &&
              sim.control_outs == sent && sim.regs[0x02] == 0x48,
              "Motor powered without its journal record");
    }
}

void test_pre_motion_allowlists()
{
    Gl845Sim sim;
    MemoryJournal journal;
    BoundedScanUsbPort port(sim, journal, captured_rgb_plan());
    static const std::uint8_t timing[2]{0x06, 0x10};
    check(port.write_sensor_pairs(timing, 2) < 0 && port.failed() &&
          sim.control_outs == 0, "Sensor write before timing accepted");

    // Forge an otherwise valid sensor batch by replacing one safe address
    // with FWDSTEP: the allowlist, not only the length, must reject it.
    Gl845Sim forged_sim;
    MemoryJournal forged_journal;
    BoundedScanUsbPort forged(forged_sim, forged_journal, captured_rgb_plan());
    ScanSetup setup(forged, forged);
    NoFeedback feedback;
    ScanOwner owner(forged, setup, feedback, captured_rgb_plan());
    check(owner.verify_or_prepare_idle_e1() && setup.prepare_timing(),
          "Allowlist precondition failed");
    constexpr std::array<std::uint8_t, 12> allowed{{
        0x16, 0x18, 0x1a, 0x1d, 0x58, 0x59, 0x70, 0x71, 0x72, 0x73, 0x76, 0x79
    }};
    const auto session = make_windows300_rgb_session_reference(kE1RegisterProfile);
    std::vector<std::uint8_t> pairs;
    for (const auto address : allowed) {
        std::uint8_t e1 = 0, target = 0;
        for (const auto& pair : kE1RegisterProfile)
            if (pair.address == address) e1 = pair.value;
        for (const auto& pair : session)
            if (pair.address == address) target = pair.value;
        if (e1 != target) { pairs.push_back(address); pairs.push_back(target); }
    }
    check(!pairs.empty(), "No sensor delta in the reference");
    pairs[0] = 0x22;
    const unsigned sent = forged_sim.control_outs;
    check(forged.write_sensor_pairs(pairs.data(), static_cast<unsigned>(pairs.size())) < 0 &&
          forged.failed() && forged_sim.control_outs == sent,
          "Forged FWDSTEP in a sensor batch reached USB");
}

void test_read_errors()
{
    Gl845Sim sim;
    MemoryJournal journal;
    BoundedScanUsbPort port(sim, journal, captured_rgb_plan());
    sim.bad_marker = true;
    std::uint8_t value = 77;
    check(!port.read_register(0x02, value) && value == 0 && port.failed() &&
          sim.control_outs == 0, "Invalid read marker accepted");
}

} // namespace

int main()
{
    try {
        test_out_of_order_operations();
        test_afe_admission();
        test_calibration_substate_refusals();
        test_shading_substate_refusals();
        test_powered_preflight();
        test_pre_motion_allowlists();
        test_read_errors();
    } catch (const std::exception& error) {
        std::fprintf(stderr, "FAILED: %s\n", error.what());
        return 1;
    }
    std::puts("OPTICBOOK4800_SCAN_USB_PORT_OK");
    return 0;
}
