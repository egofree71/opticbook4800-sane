// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef OPTICBOOK4800_SANE_DEVICE_H
#define OPTICBOOK4800_SANE_DEVICE_H

/**
 * @file
 * @brief SANE handle logic of the standalone `opticbook4800` backend.
 *
 * Options, parameters and start/read/cancel/close over an injected Acquirer,
 * which owns all hardware access (real or simulated).
 *
 * Contract (SANE 1.0 standard, sections 3.2, 4.3 and 4.4):
 * Integer 100..1200 dpi, default 300; color, gray and software B&W.
 * Geometry is in mm with a 12.7 mm minimum extent on each axis at start.
 * Range clamping reports INEXACT; parameter/option changes report the relevant
 * RELOAD flags. Threshold is active only in manual B&W (adaptive off by default).
 * A successful read sequence delivers exactly lines x bytes_per_line bytes
 * before EOF; the separately reported worker release includes return and
 * rest. The optional last-cycle-failed status reports the completed worker
 * outcome, not live hardware health. Cancellation uses CancelChannel only.
 *
 * Panel sensors report presses once via ButtonMonitor; without a button source
 * they are inactive and read false. A press never starts a scan by itself.
 * Presence reports attachment, not readiness; explicit standby actions run
 * only at recognized rest. The frontend owns the automatic idle policy.
 */

#include "../backend/opticbook4800/opticbook4800_image_modes.h"
#include "../backend/opticbook4800/opticbook4800_adaptive_threshold.h"
#include "../backend/opticbook4800/opticbook4800_log.h"
#include "../backend/opticbook4800/opticbook4800_sane_geometry.h"
#include "opticbook4800_sane_buttons.h"

#include <sane/sane.h>
#include <sane/saneopts.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <memory>
#include <functional>
#include <mutex>
#include <pthread.h>
#include <string>
#include <thread>
#include <vector>

namespace opticbook4800 {
namespace saneapi {

/** Hardware side of a handle. One worker owns acquisition until release. */
class Acquirer {
public:
    /**
     * @brief Publishes an immutable prefix of presented rows in shared storage.
     * Arguments: stable, non-resizable frame allocation, extent in full-platen
     * coordinates, cumulative complete rows (which the consumer may compact),
     * and a completion flag. Completion requires verified raw transfer and image
     * finish. Later calls use the same allocation. Returns a publication status.
     * Called serially, never on the USB read path.
     */
    using FramePublisher = std::function<SANE_Status(
        const std::shared_ptr<std::vector<std::uint8_t>>&, const PixelRect&, unsigned, bool)>;
    virtual ~Acquirer() = default;
    /**
     * Full-platen coordinate reference at @p dpi in 100..1200.
     * 300 is the reference surface of the
     * coordinate ranges.
     */
    virtual PlatenGeometry geometry(std::uint32_t dpi) const = 0;
    /** Minimum selected extent in SANE fixed-point mm. */
    virtual std::int64_t minimum_selection_fixed() const { return kMinimumSelectionFixed; }
    /** Caller thread, inside sane_start(): checks and resource claims that
     *  must fail before any hardware action (journal, permissions, device). */
    virtual SANE_Status prepare(std::string& reason) = 0;
    /**
     * Worker thread: the complete validated acquisition for @p mode at
     * @p dpi (100..1200), covering @p rect in geometry(dpi) with
     * acquired_bytes_per_pixel(mode) bytes each: the
     * lane-aligned RGB8 image for COLOR, the gray8 image otherwise. Publishes
     * complete rows as available, then marks the image complete after verified
     * image completion, before finishing HOME and rest. Publication failure
     * must not skip rest.
     */
    virtual SANE_Status acquire(ImageMode mode, std::uint32_t dpi, const PixelRect& rect,
                                const FramePublisher& publish, std::string& reason,
                                const std::atomic<bool>& cancel) = 0;
    /** After acquire(), in the worker thread: releases what prepare() claimed. */
    virtual void release() = 0;
    /**
     * Button endpoint of this handle, or null when the buttons are disabled
     * (the sensor options are then inactive). Owned by the Acquirer; called
     * only with the Device lock held and never during acquire().
     */
    virtual ButtonEventSource* buttons() { return nullptr; }
    /** Descriptor-only attachment identity; zero means absent, not busy. */
    virtual SANE_Status presence(unsigned&) { return SANE_STATUS_UNSUPPORTED; }
    /** Explicitly change the firmware timer under the material lock. */
    virtual SANE_Status standby(bool) { return SANE_STATUS_UNSUPPORTED; }
    virtual bool supports_standby() const { return false; }
};

enum Option {
    OPT_NUM_OPTS = 0,
    OPT_MODE_GROUP,
    OPT_MODE,
    OPT_THRESHOLD,
    OPT_RESOLUTION,
    OPT_PREVIEW,
    OPT_GEOMETRY_GROUP,
    OPT_TL_X,
    OPT_TL_Y,
    OPT_BR_X,
    OPT_BR_Y,
    OPT_SENSOR_GROUP,
    OPT_BUTTON_COLOR,
    OPT_BUTTON_GRAY,
    OPT_BUTTON_BW,
    OPT_BUTTON_DELETE,
    OPT_SCAN_BUSY,
    OPT_IMAGE_PROCESSING_GROUP,
    OPT_ADAPTIVE_THRESHOLD,
    OPT_POWER_GROUP,
    OPT_SCANNER_PRESENT,
    OPT_STANDBY_ARM,
    OPT_SCANNER_CONNECTION,
    OPT_STANDBY_DISARM,
    OPT_CYCLE_STATUS_GROUP,
    OPT_LAST_CYCLE_FAILED,
    NUM_OPTIONS
};

/**
 * @brief Cancellation flag and select() wakeup of the single SANE handle.
 *
 * sane_cancel() may run in a signal handler, possibly while another thread
 * closes the handle. The backend therefore keeps one channel for the whole
 * process (static storage, trivial destructor) and lends it to each Device:
 * request() touches only this object, so a cancellation racing the
 * destruction of its handle never reaches freed memory or a closed pipe.
 * The pipe is created by the first open() and closed only by close(), which
 * the backend calls from sane_exit() when no handle exists.
 */
class CancelChannel {
public:
    /** Creates the nonblocking, close-on-exec pipe once.
     * @throws std::runtime_error If pipe creation or descriptor configuration fails.
     */
    void open();
    /** Closes the pipe. @pre No Device uses the channel. */
    void close() noexcept;
    bool is_open() const noexcept { return read_fd_.load() >= 0; }
    /** Async-signal-safe: lock-free atomics and one nonblocking write. */
    void request() noexcept;
    /** Clears the flag only after the preceding worker has released resources.
     * Pending wakeups stay until drain(); generation() still distinguishes new requests. */
    void clear() noexcept { requested_.store(false); }
    bool requested() const noexcept { return requested_.load(); }
    /** Distinguishes a new cancellation from the preceding worker's flag. */
    unsigned generation() const noexcept { return generation_.load(); }
    /** The flag polled by the acquisition at its cancellation boundaries. */
    const std::atomic<bool>& flag() const noexcept { return requested_; }
    /** Makes the read end readable (frame or terminal status available). @return False on a pipe error. */
    bool notify() noexcept;
    /** Consumes pending wakeups without waiting for new ones. */
    void drain() noexcept;
    /** Read end returned by sane_get_select_fd(); -1 when closed. */
    int read_fd() const noexcept { return read_fd_.load(); }

private:
    std::atomic<bool> requested_{false};
    std::atomic<unsigned> generation_{0};
    std::atomic<int> read_fd_{-1};
    std::atomic<int> write_fd_{-1};
};

/** Reports a SANE-layer message through the logger (component `sane`). */
inline void log_message(logging::Level level, const std::string& text)
{
    logging::log(level, "sane", text);
}

/** Sink for the panel-button monitor (component `buttons`, information level). */
inline void log_button_message(const std::string& text)
{
    logging::log(logging::Level::Info, "buttons", text);
}

/**
 * @brief Owns a SANE handle, its options, acquisition worker and presented frame.
 * The worker owns hardware access; frontend calls manipulate options and consume
 * the available image prefix. Cancellation requests never directly command hardware.
 */
class Device {
public:
    /**
     * @brief Takes ownership of a non-null acquirer and borrows the cancellation channel.
     * @param channel Open channel that outlives this Device (see CancelChannel).
     * @throws std::logic_error If the channel is closed or the declared geometry
     *         has the wrong resolution.
     */
    Device(std::unique_ptr<Acquirer> acquirer, CancelChannel& channel);

    /** @brief Requests cancellation and joins the worker through its cleanup.
     * Worker completion alone does not guarantee physical HOME after an error. */
    ~Device();

    Device(const Device&) = delete;
    Device& operator=(const Device&) = delete;

    /**
     * @brief Returns the handle-owned descriptor for a zero-based option index.
     * @return Null if the index is outside the descriptor array.
     */
    const SANE_Option_Descriptor* descriptor(SANE_Int option) const;

    /**
     * @brief Gets or sets a SANE option using its declared value representation.
     * @param option Zero-based option index.
     * @param action GET_VALUE or SET_VALUE; unsupported actions are rejected.
     * @param value Caller-owned buffer of the size and type given by the descriptor.
     * @param info Optional SANE_INFO flags for reloads and inexact values.
     * @return GOOD on success, INVAL for invalid requests, DEVICE_BUSY when setting
     *         options during an active frame.
     */
    SANE_Status control(SANE_Int option, SANE_Action action, void* value, SANE_Int* info);

    /**
     * @brief Returns the presentation geometry and format, not the raw hardware frame.
     * @param params Non-null writable SANE parameter structure.
     * After start, reports the frozen frame parameters until EOF or cancellation.
     */
    SANE_Status parameters(SANE_Parameters* params);

    /**
     * @brief Admits and starts one asynchronous acquisition using the current options.
     * @return GOOD when the worker starts, not when acquisition finishes.
     * Waits interruptibly for the previous worker after EOF or cancellation.
     * Refuses an unread active frame or concurrent start.
     */
    SANE_Status start();

    /**
     * @brief Delivers up to max_length bytes of the processed frame.
     * @param data Writable caller buffer of at least max_length bytes.
     * @param max_length Nonnegative byte count.
     * @param length Non-null output for the number of bytes copied; zero when no data.
     * @return GOOD for data or a nonblocking empty read, EOF at frame end, or the terminal error/cancellation.
     * Blocking mode waits for processed bytes or terminal status.
     */
    SANE_Status read(SANE_Byte* data, SANE_Int max_length, SANE_Int* length);

    /** Async-signal-safe: request only, wake select() without touching USB. */
    void cancel() noexcept { channel_.request(); }

    /**
     * @brief Selects blocking or nonblocking reads for the current frame.
     * @return INVAL before a frame has started; otherwise GOOD.
     * The next start restores blocking mode.
     */
    SANE_Status set_io_mode(SANE_Bool non_blocking);

    /**
     * @brief Provides the handle-owned notification descriptor for select/poll.
     * @param fd Output file descriptor; the frontend must not close it.
     * Readability signals available frame data or a terminal status, not raw USB data.
     */
    SANE_Status select_fd(SANE_Int* fd);

    /** For tests: true while the hardware acquisition runs. */
    bool acquiring();


private:
    enum class State { IDLE, ACQUIRING, STREAMING, END_OF_FRAME, FAILED };

    static bool is_button(SANE_Int option)
    {
        return option >= OPT_BUTTON_COLOR && option <= OPT_BUTTON_DELETE;
    }

    /** Sensor value; reads the endpoint only between acquisitions. */
    SANE_Word button_value_unlocked(SANE_Int option);

    /** Disables POSIX thread cancellation for its lifetime (restores the state). */
    struct CancelDeferral {
        CancelDeferral() { pthread_setcancelstate(PTHREAD_CANCEL_DISABLE, &previous); }
        ~CancelDeferral() { pthread_setcancelstate(previous, nullptr); }
        CancelDeferral(const CancelDeferral&) = delete;
        CancelDeferral& operator=(const CancelDeferral&) = delete;
        int previous = PTHREAD_CANCEL_ENABLE;
    };

    /**
     * Reports acquisition or streaming while cancellation is not requested; caller holds mutex_.
     */
    bool active_unlocked() const;

    /** Reports a pending cancellation once while the worker is still running; caller holds mutex_. */
    void report_cancel_unlocked() noexcept;

    /** Discards the handle's share of a cancelled frame; caller holds mutex_. */
    void discard_cancelled_frame_unlocked() noexcept;

    /** Image geometry at @p dpi, as declared by the acquirer. */
    PlatenGeometry platen_at(std::uint32_t dpi) const;

    /**
     * Converts the selected SANE coordinates into a pixel rectangle at the selected resolution;
     * caller holds mutex_.
     */
    PixelRect current_rect_unlocked() const;

    ImageMode mode_unlocked() const { return static_cast<ImageMode>(values_[OPT_MODE]); }

    /**
     * SANE names, indexed by ImageMode; null-terminated string list.
     *
     * Uses the conventional saneopts.h names; Lineart is host-thresholded gray.
     */
    static const SANE_String_Const* mode_names();

    /**
     * Updates both threshold options' availability for the current image mode; caller holds
     * mutex_.
     */
    void set_threshold_activity_unlocked();

    /** @brief Derives SANE dimensions, depth and row stride from the output pixel rectangle. */
    static SANE_Parameters parameters_for(const PixelRect& rect, ImageMode mode);

    /**
     * Worker thread: the whole acquisition, then the release of the claimed
     * resources and the final state for the frontend. Never throws: it is a
     * thread entry point, and an escaping exception would terminate the
     * process. Unexpected exceptions are logged before the persistent log is
     * released.
     */
    void run(PixelRect rect, ImageMode mode, std::uint8_t threshold, std::uint32_t dpi,
             std::unique_ptr<AdaptiveThreshold> adaptive) noexcept;
    /** Logs (ERROR) the exception being handled, prefixed; never throws or allocates. */
    static void report_worker_exception(const char* prefix, const char* file, int line,
                                        const char* function) noexcept;
    /** Hands back what prepare() claimed after a start that could not launch its worker; caller holds the lock. */
    void fail_start_unlocked(bool log_exception) noexcept;

    /** Initializes the option descriptors and their constraints for this handle. */
    void build_descriptors();

    /** Initializes a read-only Boolean button sensor descriptor. */
    void sensor(SANE_Option_Descriptor& d, SANE_String_Const name, SANE_String_Const title,
                SANE_String_Const desc) const;

    /** Initializes a SANE option-group descriptor with the supplied title. */
    static void group(SANE_Option_Descriptor& d, SANE_String_Const title);

    /** Initializes a fixed-point millimetre coordinate descriptor borrowing the supplied range. */
    static void coordinate(SANE_Option_Descriptor& d, SANE_String_Const name,
                           SANE_String_Const title, SANE_String_Const desc,
                           const SANE_Range* range);

    /** 8-bit gray sample; white from this value up (SANE "threshold"). */
    const SANE_Range threshold_range_{0, 255, 0};

    std::unique_ptr<Acquirer> acquirer_;
    std::unique_ptr<ButtonMonitor> buttons_;
    unsigned observed_connection_ = 0;
    const PlatenGeometry platen_;
    SANE_Range x_range_{}, y_range_{};
    SANE_Range resolution_range_{kMinResolution, kMaxResolution, 1};
    SANE_Option_Descriptor descriptors_[NUM_OPTIONS]{};
    SANE_Word values_[NUM_OPTIONS]{};

    std::mutex mutex_;
    std::condition_variable changed_;
    std::thread worker_;
    CancelChannel& channel_;
    State state_ = State::IDLE;
    bool finished_ = true;
    bool starting_ = false;
    bool cancel_reported_ = false;
    bool non_blocking_ = false;
    SANE_Status status_ = SANE_STATUS_GOOD;
    SANE_Parameters started_{};
    std::shared_ptr<std::vector<std::uint8_t>> data_;
    std::size_t available_ = 0; ///< Immutable SANE bytes published so far.
    std::size_t offset_ = 0;
};

} // namespace saneapi
} // namespace opticbook4800

#endif
