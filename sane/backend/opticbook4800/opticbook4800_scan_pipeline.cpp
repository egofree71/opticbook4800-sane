// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/**
 * @file
 * @brief Composition of checked hardware stages and exact image transport.
 *
 * This file has no USB register writer and no executable motor operation.
 * Stage callbacks come from the checked owner or from test doubles; profile and
 * device authorization are enforced by the shared acquisition and port.
 */

#include "opticbook4800_exception_report.h"
#include "opticbook4800_log.h"
#include "opticbook4800_registers.h"
#include "opticbook4800_usb_protocol.h"
#include "opticbook4800_scan_pipeline.h"

#include <algorithm>
#include <array>
#include <cstdio>
#include <stdexcept>

namespace opticbook4800 {

ScanPipeline::ScanPipeline(ScanHardwareStages& stages,
                                   ImageUsbPort& image_usb,
                                   RawImageOutput& output, const ScanPlan& plan,
                                   const std::atomic<bool>* early_cancel) noexcept
    : stages_(stages), image_usb_(image_usb), output_(output),
      early_cancel_(early_cancel), plan_(plan) {}

ScanResult ScanPipeline::stop(ScanDisposition disposition) noexcept
{
    const ScanPhase last = phase_;

    phase_ = ScanPhase::TERMINAL;
    return {disposition, last, image_bytes_};
}

ScanPipeline::ImageTransfer ScanPipeline::receive_main_image(FrameAcquisition& image,
                                                             std::uint64_t declared_bytes)
{
    std::array<std::uint8_t, kMaxBulkReadBytes> buffer{};
    std::uint64_t consumed = 0;
    while (consumed < declared_bytes) {
        const auto count = static_cast<std::size_t>(std::min<std::uint64_t>(
            buffer.size(), declared_bytes - consumed));
        bool read_ok;
        try {
            read_ok = image.read_exact(count, buffer.data());
        } catch (...) {
            image_bytes_ = image.received_bytes();
            throw;
        }

        image_bytes_ = image.received_bytes();
        if (!read_ok || !output_.write(buffer.data(), count))
            return ImageTransfer::FAILED;
        consumed += count;

        // The vendor closes an outstanding AHB read between complete
        // image blocks, with one additional 512-byte packet. Near EOF
        // there may no longer be a full packet to consume: finish normally.
        if (early_cancel_ && early_cancel_->load() &&
            consumed % kCancelImagePacketBytes == 0 &&
            declared_bytes - consumed > kCancelImagePacketBytes) {
            return image_usb_.cancel_image_and_rest() ? ImageTransfer::CANCELLED_RESTED
                                                      : ImageTransfer::FAILED;
        }
    }

    return ImageTransfer::COMPLETE;
}

ScanResult ScanPipeline::run(MainStartMode mode, const ImageCompleteObserver& observer)
{
    if (used_)
        return stop(ScanDisposition::BLOCKED_BEFORE_MOTION);

    used_ = true;

    const auto failed = [this]() {
        return stop(motion_possible_ ? ScanDisposition::RECOVERY_REQUIRED :
                    ScanDisposition::BLOCKED_BEFORE_MOTION);
    };

    // Validate geometry and mode before any device callback.
    try {
        const auto& plan = plan_;
        const auto& frame = plan.frame;
        if (plan.mode != mode ||
            static_cast<std::uint64_t>(frame.width_pixels) * frame.raw_lines *
            frame.bytes_per_pixel != frame.declared_bytes ||
            !stages_.supports_mode(mode)) return failed();

        if (early_cancel_ && early_cancel_->load())
            return stop(ScanDisposition::CANCELLED_BEFORE_MOTION);

        phase_ = ScanPhase::VERIFY_E1;
        if (!stages_.verify_or_prepare_idle_e1()) return failed();

        // This stage is read-only. Once timing/sensor staging begins,
        // deferring to the main boundary avoids leaving a partial E1.
        if (early_cancel_ && early_cancel_->load())
            return stop(ScanDisposition::CANCELLED_BEFORE_MOTION);

        phase_ = ScanPhase::CONFIGURE_SENSOR;
        if (!stages_.configure_sensor_afe_buffers(mode))
            return failed();

        phase_ = ScanPhase::CHECK_BEFORE_MOTION;
        MotorAuditStatus pre_motion{};
        if (!stages_.read_motor_audit_status(pre_motion) ||
            !motor_audit_ready_before_motion(pre_motion)) return failed();

        // Software policy: mark recovery as required BEFORE invoking a stage
        // which may energize the motor. Never infer recovery from USB success.
        phase_ = ScanPhase::CALIBRATE_POSITION;
        motion_possible_ = true;
        if (!stages_.calibrate_and_position(mode)) return failed();

        // Software policy: keep configuration separate from the scan trigger.
        phase_ = ScanPhase::PREPARE_MAIN_SCAN;
        if (!stages_.prepare_main_image(mode)) return failed();

        phase_ = ScanPhase::CHECK_BEFORE_MAIN;
        MotorAuditStatus pre_main{};
        if (!stages_.read_motor_audit_status(pre_main) ||
            !motor_audit_ready_before_main(pre_main)) return failed();

        phase_ = ScanPhase::VERIFY_MAIN_READY;
        MainStartSnapshot ready;
        if (!stages_.read_main_ready_snapshot(ready) ||
            !compare_main_ready(ready, plan).matches()) return failed();

        // Derive image geometry from the already validated pre-start state,
        // not from registers that may change after the main scan has started motion.
        // Only REG01.SCAN is different at the captured main-start boundary.
        MainStartSnapshot read_context = ready;
        read_context.add(gl845::REG_0x01, 0x23);
        const auto reference = main_image_read_reference(read_context, plan);

        MainImageUsbBridge bridge(image_usb_);
        MainImageBulkSource source(bridge, reference);
        if (reference.declared_bytes != frame.declared_bytes) return failed();

        phase_ = ScanPhase::START_MAIN_SCAN;
        if (!stages_.start_main_image(mode)) return failed();

        phase_ = ScanPhase::VERIFY_MAIN_START;
        MainStartSnapshot observed;
        if (!stages_.read_main_start_snapshot(observed))
            return failed();

        const auto comparison = compare_main_start(observed, plan);
        if (!comparison.matches()) {
            // Diagnostic only: aborting after the main scan starts strands a
            // motorized acquisition. USB read failure remains fatal.
            char text[200];
            std::snprintf(text, sizeof text,
                          "main-start readback differs (%zu missing, %zu mismatched); "
                          "continuing image reception with verified pre-start geometry.",
                          comparison.missing, comparison.mismatched);
            logging::log(logging::Level::Warning, "scan", text);
        }

        FrameAcquisition image(source, reference.declared_bytes);

        phase_ = ScanPhase::READ_IMAGE;
        if (!bridge.arm(source, reference))
            return failed();

        switch (receive_main_image(image, reference.declared_bytes)) {
            case ImageTransfer::CANCELLED_RESTED: return stop(ScanDisposition::CANCELLED_RESTED);
            case ImageTransfer::FAILED: return failed();
            case ImageTransfer::COMPLETE: break;
        }

        if (image.state() != AcquisitionState::COMPLETE || source.remaining_bytes() != 0)
            return failed();

        phase_ = ScanPhase::FINISH_MAIN_IMAGE;
        if (!stages_.finish_main_image()) return failed();

        bool observer_ok = true;
        try {
            if (observer) observer();
        } catch (...) {
            diagnostics::note_unless_refusal("scan", OPTICBOOK4800_SITE);
            // Host image processing cannot relieve the duty to finish HOME.
            observer_ok = false;
        }

        phase_ = ScanPhase::VERIFY_HOME_IDLE;

        // A complete frame alone is NEVER a HOME/motor-idle confirmation.
        // This callback must implement independently audited hardware checks.
        if (!stages_.confirm_home_idle_and_rest())
            return failed();

        return stop(observer_ok ? ScanDisposition::COMPLETE :
                                  ScanDisposition::IMAGE_CALLBACK_FAILED_RESTED);
    } catch (...) {
        diagnostics::note_unless_refusal("scan", OPTICBOOK4800_SITE);
        // Fail closed; an exception after motion may have started requires
        // recovery through standard admission, never an unreviewed STOP/HOME write.
        return failed();
    }
}

} // namespace opticbook4800
