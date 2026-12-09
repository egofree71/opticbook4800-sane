// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

/** @file @brief SANE device, worker, option and frame lifecycle implementation. */
#include "opticbook4800_sane_device.h"
#include "../backend/opticbook4800/opticbook4800_exception_report.h"

#include <cerrno>
#include <fcntl.h>
#include <type_traits>
#include <unistd.h>

namespace opticbook4800 {
namespace saneapi {

static_assert(ATOMIC_BOOL_LOCK_FREE == 2 && ATOMIC_INT_LOCK_FREE == 2,
              "sane_cancel() requires lock-free atomics");
static_assert(std::is_trivially_destructible<CancelChannel>::value,
              "A static CancelChannel must outlive every possible sane_cancel()");

void CancelChannel::open()
{
    if (is_open()) return;
    int fds[2] = {-1, -1};
    if (::pipe(fds) != 0) throw std::runtime_error("pipe() failed");
    for (int fd : fds) {
        const int flags = ::fcntl(fd, F_GETFL);
        if (flags < 0 || ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0 ||
            ::fcntl(fd, F_SETFD, FD_CLOEXEC) < 0) {
            ::close(fds[0]);
            ::close(fds[1]);
            throw std::runtime_error("nonblocking cancellation pipe setup failed");
        }
    }
    write_fd_.store(fds[1]);
    read_fd_.store(fds[0]);
}

void CancelChannel::close() noexcept
{
    const int write_fd = write_fd_.exchange(-1);
    const int read_fd = read_fd_.exchange(-1);
    if (write_fd >= 0) ::close(write_fd);
    if (read_fd >= 0) ::close(read_fd);
}

void CancelChannel::request() noexcept
{
    const int saved_errno = errno;
    // Advance before setting the flag so a new start cannot erase a racing request.
    generation_.fetch_add(1);
    requested_.store(true);
    // Nonblocking: a full pipe is already readable.
    const int fd = write_fd_.load();
    const char token = 1;
    if (fd >= 0) {
        const ssize_t written = ::write(fd, &token, 1);
        (void)written;
    }
    errno = saved_errno;
}

bool CancelChannel::notify() noexcept
{
    const int fd = write_fd_.load();
    const char token = 1;
    return fd >= 0 && (::write(fd, &token, 1) == 1 || errno == EAGAIN);
}

void CancelChannel::drain() noexcept
{
    const int fd = read_fd_.load();
    char buffer[16];
    while (fd >= 0 && ::read(fd, buffer, sizeof buffer) > 0) {}
}

Device::Device(std::unique_ptr<Acquirer> acquirer, CancelChannel& channel)
        : acquirer_(std::move(acquirer)), platen_(acquirer_->geometry(kDefaultResolution)),
          channel_(channel)
{
    if (platen_.dpi != kDefaultResolution)
        throw std::logic_error("Acquirer geometry of another resolution");
    if (!channel_.is_open()) throw std::logic_error("Cancellation channel is not open");
    if (ButtonEventSource* source = acquirer_->buttons())
        buttons_.reset(new ButtonMonitor(*source, &log_button_message));
    x_range_ = {0, max_fixed_mm(platen_.width_px, platen_.dpi), 0};
    y_range_ = {0, max_fixed_mm(platen_.height_px, platen_.dpi), 0};
    build_descriptors();
    values_[OPT_NUM_OPTS] = NUM_OPTIONS;
    values_[OPT_MODE] = static_cast<SANE_Word>(ImageMode::COLOR);
    values_[OPT_THRESHOLD] = kDefaultBlackWhiteThreshold;
    values_[OPT_ADAPTIVE_THRESHOLD] = SANE_FALSE;
    values_[OPT_RESOLUTION] = static_cast<SANE_Word>(kDefaultResolution);
    values_[OPT_PREVIEW] = SANE_FALSE;
    values_[OPT_TL_X] = 0;
    values_[OPT_TL_Y] = 0;
    values_[OPT_BR_X] = x_range_.max;
    values_[OPT_BR_Y] = y_range_.max;
}

Device::~Device()
{
    // Never abandon a running acquisition: it holds the scanner until
    // the validated sequence ends at HOME. Waiting is the only safe exit.
    channel_.request();
    {
        std::lock_guard<std::mutex> lock(mutex_);
        report_cancel_unlocked();
    }
    if (worker_.joinable()) worker_.join();
}

const SANE_Option_Descriptor* Device::descriptor(SANE_Int option) const
{
    if (option < 0 || option >= NUM_OPTIONS) return nullptr;
    return &descriptors_[option];
}

SANE_Status Device::control(SANE_Int option, SANE_Action action, void* value, SANE_Int* info)
{
    if (info) *info = 0;
    if (option < 0 || option >= NUM_OPTIONS) return SANE_STATUS_INVAL;
    const SANE_Option_Descriptor& d = descriptors_[option];
    if (d.type == SANE_TYPE_GROUP) return SANE_STATUS_INVAL;
    // SANE buttons have no value, and only SET_VALUE is meaningful.
    // Every other option still requires a non-null value buffer.
    if (d.type == SANE_TYPE_BUTTON) {
        if (action != SANE_ACTION_SET_VALUE) return SANE_STATUS_INVAL;
    } else if (!value) return SANE_STATUS_INVAL;
    std::lock_guard<std::mutex> lock(mutex_);
    discard_cancelled_frame_unlocked();
    if (action == SANE_ACTION_GET_VALUE) {
        // Pure software status: finished_ is set only after resource release.
        if (option == OPT_SCAN_BUSY) {
            *static_cast<SANE_Word*>(value) =
                (starting_ || (worker_.joinable() && !finished_)) ? SANE_TRUE : SANE_FALSE;
            return SANE_STATUS_GOOD;
        }
        if (option == OPT_SCANNER_PRESENT || option == OPT_SCANNER_CONNECTION) {
            if (!SANE_OPTION_IS_ACTIVE(d.cap)) return SANE_STATUS_INVAL;
            if (starting_ || (worker_.joinable() && !finished_)) return SANE_STATUS_DEVICE_BUSY;
            const CancelDeferral defer;
            unsigned connection = 0;
            const auto status = acquirer_->presence(connection);
            if (status != SANE_STATUS_GOOD) return status;
            if (connection != observed_connection_ && buttons_) buttons_->connection_changed();
            observed_connection_ = connection;
            *static_cast<SANE_Word*>(value) = option == OPT_SCANNER_CONNECTION ?
                static_cast<SANE_Word>(connection) : (connection != 0 ? SANE_TRUE : SANE_FALSE);
            return SANE_STATUS_GOOD;
        }
        if (is_button(option)) {
            *static_cast<SANE_Word*>(value) = button_value_unlocked(option);
            return SANE_STATUS_GOOD;
        }
        if (option == OPT_MODE)
            std::strcpy(static_cast<char*>(value), mode_names()[values_[OPT_MODE]]);
        else
            *static_cast<SANE_Word*>(value) = values_[option];
        return SANE_STATUS_GOOD;
    }
    if (action != SANE_ACTION_SET_VALUE || !SANE_OPTION_IS_SETTABLE(d.cap) ||
        !SANE_OPTION_IS_ACTIVE(d.cap))
        return SANE_STATUS_INVAL;
    if (active_unlocked()) return SANE_STATUS_DEVICE_BUSY;
    if (option == OPT_STANDBY_ARM || option == OPT_STANDBY_DISARM) {
        if (starting_ || (worker_.joinable() && !finished_)) return SANE_STATUS_DEVICE_BUSY;
        const CancelDeferral defer;
        return acquirer_->standby(option == OPT_STANDBY_ARM);
    }
    SANE_Int flags = 0;
    switch (option) {
    case OPT_MODE: {
        const char* requested = static_cast<const char*>(value);
        SANE_Word index = 0;
        while (mode_names()[index] && std::strcmp(requested, mode_names()[index]) != 0)
            ++index;
        if (!mode_names()[index]) return SANE_STATUS_INVAL;
        if (values_[OPT_MODE] != index)
            flags = SANE_INFO_RELOAD_PARAMS | SANE_INFO_RELOAD_OPTIONS;
        values_[OPT_MODE] = index;
        set_threshold_activity_unlocked();
        break;
    }
    case OPT_THRESHOLD: {
        // Same handling as the coordinates: clamped, reported INEXACT.
        SANE_Word& requested = *static_cast<SANE_Word*>(value);
        const SANE_Word clamped = std::max(threshold_range_.min,
                                           std::min(threshold_range_.max, requested));
        if (clamped != requested) {
            requested = clamped;
            flags |= SANE_INFO_INEXACT;
        }
        values_[option] = clamped;               // never changes the parameters
        break;
    }
    case OPT_RESOLUTION: {
        // Every integer in the supported range is exact.
        SANE_Word& requested = *static_cast<SANE_Word*>(value);
        const SANE_Word chosen = std::max(resolution_range_.min,
                                         std::min(resolution_range_.max, requested));
        if (chosen != requested) {
            requested = chosen;
            flags |= SANE_INFO_INEXACT;
        }
        values_[option] = chosen;
        flags |= SANE_INFO_RELOAD_PARAMS;
        break;
    }
    case OPT_PREVIEW: {
        const SANE_Word requested = *static_cast<SANE_Word*>(value);
        if (requested != SANE_TRUE && requested != SANE_FALSE) return SANE_STATUS_INVAL;
        values_[option] = requested;
        break;
    }
    case OPT_ADAPTIVE_THRESHOLD: {
        const SANE_Word requested = *static_cast<SANE_Word*>(value);
        if (requested != SANE_TRUE && requested != SANE_FALSE) return SANE_STATUS_INVAL;
        if (requested != values_[option]) {
            values_[option] = requested;
            set_threshold_activity_unlocked();
            flags |= SANE_INFO_RELOAD_OPTIONS;
        }
        break;
    }
    default: {
        const SANE_Range& range = option == OPT_TL_X || option == OPT_BR_X ? x_range_ : y_range_;
        SANE_Word& requested = *static_cast<SANE_Word*>(value);
        const SANE_Word clamped = std::max(range.min, std::min(range.max, requested));
        if (clamped != requested) {
            requested = clamped;
            flags |= SANE_INFO_INEXACT;
        }
        if (values_[option] != clamped) flags |= SANE_INFO_RELOAD_PARAMS;
        values_[option] = clamped;
        break;
    }
    }
    if (info) *info = flags;
    return SANE_STATUS_GOOD;
}

SANE_Status Device::parameters(SANE_Parameters* params)
{
    if (!params) return SANE_STATUS_INVAL;
    std::lock_guard<std::mutex> lock(mutex_);
    discard_cancelled_frame_unlocked();
    const bool started = (state_ == State::ACQUIRING || state_ == State::STREAMING) &&
                         !channel_.requested();
    *params = started ? started_ : parameters_for(current_rect_unlocked(), mode_unlocked());
    return SANE_STATUS_GOOD;
}

SANE_Status Device::start()
{
    std::unique_lock<std::mutex> lock(mutex_);
    discard_cancelled_frame_unlocked();
    const auto generation = channel_.generation();
    if (active_unlocked()) return SANE_STATUS_DEVICE_BUSY;
    if (worker_.joinable()) {
        if (!finished_) {
            // Keep the previous cancellation asserted until its worker exits.
            // A new request interrupts only this wait, not the cleanup.
            starting_ = true;
            constexpr auto cancelPoll = std::chrono::milliseconds(100);
            while (!finished_ && channel_.generation() == generation)
                changed_.wait_for(lock, cancelPoll);
            starting_ = false;
            if (channel_.generation() != generation) return SANE_STATUS_CANCELLED;
        }
        // finished_ follows release; the worker no longer takes mutex_.
        worker_.join();
    }
    channel_.clear();
    channel_.drain();
    if (channel_.generation() != generation) {
        // A cancellation may have arrived while joining or clearing the flag.
        channel_.request();
        return SANE_STATUS_CANCELLED;
    }
    if (channel_.requested()) return SANE_STATUS_CANCELLED;
    values_[OPT_LAST_CYCLE_FAILED] = SANE_FALSE;
    const PixelRect rect = current_rect_unlocked();
    const auto minimum = acquirer_->minimum_selection_fixed();
    if (!rect.valid() ||
        static_cast<std::int64_t>(values_[OPT_BR_X]) - values_[OPT_TL_X] < minimum ||
        static_cast<std::int64_t>(values_[OPT_BR_Y]) - values_[OPT_TL_Y] < minimum) {
        log_message(logging::Level::Warning,
                    "invalid scan area: select at least 12.7 mm on each axis; nothing started");
        state_ = State::IDLE;
        return SANE_STATUS_INVAL;
    }
    const ImageMode mode = mode_unlocked();
    const auto threshold = static_cast<std::uint8_t>(values_[OPT_THRESHOLD]);
    const auto dpi = static_cast<std::uint32_t>(values_[OPT_RESOLUTION]);
    std::unique_ptr<AdaptiveThreshold> adaptive;
    // Reserve all new image scratch before even claiming the scanner.
    if (mode == ImageMode::BLACK_WHITE && values_[OPT_ADAPTIVE_THRESHOLD] == SANE_TRUE) {
        try {
            adaptive.reset(new AdaptiveThreshold(rect.width(), rect.height(), dpi));
        } catch (const std::bad_alloc&) {
            state_ = State::IDLE;
            return SANE_STATUS_NO_MEM;
        } catch (...) {
            state_ = State::IDLE;
            return SANE_STATUS_IO_ERROR;
        }
        if (channel_.requested()) return SANE_STATUS_CANCELLED;
    }
    std::string reason;
    SANE_Status prepared = SANE_STATUS_IO_ERROR;
    try {
        prepared = acquirer_->prepare(reason);
    } catch (const std::bad_alloc&) {
        // prepare() may have claimed the journal before it failed.
        fail_start_unlocked(true);
        return SANE_STATUS_NO_MEM;
    } catch (...) {
        fail_start_unlocked(true);
        return SANE_STATUS_IO_ERROR;
    }
    if (prepared != SANE_STATUS_GOOD) {
        logging::log_text(logging::Level::Error, "sane", reason.c_str(),
                          "scan refused before any hardware action: ");
        state_ = State::IDLE;
        return prepared;
    }
    // From here the claimed resources (journal, lock, USB) must be handed back
    // on any failure: the worker that normally releases them does not exist yet.
    try {
        // Every press seen before this start is consumed by it.
        if (buttons_) buttons_->acquisition_started();
        started_ = parameters_for(rect, mode);
        // Release the previous page before reserving a new complete frame.
        data_.reset();
        available_ = offset_ = 0;
        status_ = SANE_STATUS_GOOD;
        finished_ = false;
        cancel_reported_ = false;
        // The I/O mode belongs to one sane_start() (SANE 4.3.12): blocking
        // again unless the frontend asks otherwise for this frame.
        non_blocking_ = false;
        state_ = State::ACQUIRING;
        try {
            worker_ = std::thread(&Device::run, this, rect, mode, threshold, dpi,
                                  std::move(adaptive));
        } catch (...) {
            // No thread could be created: a resource shortage, as before.
            fail_start_unlocked(true);
            return SANE_STATUS_NO_MEM;
        }
    } catch (const std::bad_alloc&) {
        fail_start_unlocked(true);
        return SANE_STATUS_NO_MEM;
    } catch (...) {
        fail_start_unlocked(true);
        return SANE_STATUS_IO_ERROR;
    }
    return SANE_STATUS_GOOD;
}

SANE_Status Device::read(SANE_Byte* data, SANE_Int max_length, SANE_Int* length)
{
    if (!length) return SANE_STATUS_INVAL;
    *length = 0;
    if (!data || max_length < 0) return SANE_STATUS_INVAL;
    std::unique_lock<std::mutex> lock(mutex_);
    if (state_ == State::IDLE) return SANE_STATUS_INVAL;
    // A cancellation request is not a certificate of physical return.
    // If the worker has since reported an I/O failure, expose it.
    if (state_ == State::FAILED && status_ != SANE_STATUS_CANCELLED) return status_;
    if (channel_.requested()) {
        discard_cancelled_frame_unlocked();
        report_cancel_unlocked();
        return SANE_STATUS_CANCELLED;
    }
    while (state_ == State::ACQUIRING && available_ == offset_) {
        if (non_blocking_) return SANE_STATUS_GOOD;
        // Software policy: bound the blocking reader's cancellation check
        // latency even without a condition-variable notification.
        constexpr unsigned kReaderCancelPollMs = 100;
        changed_.wait_for(lock, std::chrono::milliseconds(kReaderCancelPollMs));
        if (state_ == State::FAILED && status_ != SANE_STATUS_CANCELLED) return status_;
        if (channel_.requested()) {
            discard_cancelled_frame_unlocked();
            report_cancel_unlocked();
            return SANE_STATUS_CANCELLED;
        }
    }
    if (state_ == State::FAILED) return status_;
    const std::size_t remaining = available_ - offset_;
    if (remaining == 0) {
        state_ = State::END_OF_FRAME;
        // The frontend consumed the page. Keep no large buffer across
        // an idle period in a multipage session.
        data_.reset();
        available_ = offset_ = 0;
        return SANE_STATUS_EOF;
    }
    const std::size_t count = std::min(remaining, static_cast<std::size_t>(max_length));
    std::memcpy(data, data_->data() + offset_, count);
    offset_ += count;
    *length = static_cast<SANE_Int>(count);
    if (offset_ == available_ && state_ == State::ACQUIRING) {
        // Level-triggered readiness: no unread prefix remains. Publication
        // holds the same mutex; a concurrent signal-handler cancel must be
        // re-signalled if its wakeup was consumed by this drain.
        channel_.drain();
        if (channel_.requested()) channel_.notify();
    }
    return SANE_STATUS_GOOD;
}

void Device::report_cancel_unlocked() noexcept
{
    if (finished_ || cancel_reported_ || state_ != State::ACQUIRING) return;
    cancel_reported_ = true;
    // Never print from sane_cancel(): frontends may call it in a signal handler.
    // The worker may fail rather than reach HOME; do not promise a safe return.
    log_message(logging::Level::Info,
                "Cancellation requested; waiting for the current "
                "stage and scanner return to finish. Please do not interrupt.");
}

void Device::discard_cancelled_frame_unlocked() noexcept
{
    if (!channel_.requested()) return;
    // The acquirer/presentation owns its share until it stops accessing the
    // frame. A publisher checks cancellation again under this same mutex.
    data_.reset();
    available_ = offset_ = 0;
}

SANE_Status Device::set_io_mode(SANE_Bool non_blocking)
{
    std::lock_guard<std::mutex> lock(mutex_);
    discard_cancelled_frame_unlocked();
    if (state_ == State::IDLE) return SANE_STATUS_INVAL;
    non_blocking_ = non_blocking == SANE_TRUE;
    return SANE_STATUS_GOOD;
}

SANE_Status Device::select_fd(SANE_Int* fd)
{
    if (!fd) return SANE_STATUS_INVAL;
    std::lock_guard<std::mutex> lock(mutex_);
    discard_cancelled_frame_unlocked();
    if (state_ == State::IDLE) return SANE_STATUS_INVAL;
    *fd = channel_.read_fd();
    return SANE_STATUS_GOOD;
}

bool Device::acquiring()
{
    std::lock_guard<std::mutex> lock(mutex_);
    return worker_.joinable() && !finished_;
}

SANE_Word Device::button_value_unlocked(SANE_Int option)
{
    if (!buttons_) return SANE_FALSE;
    // A frontend may cancel its polling thread during sane_control_option().
    // Cancellation inside the endpoint read would skip the release of interface 0 and leave it
    // claimed, refusing every later scan of other processes. Deferred
    // here, it takes effect at the poller's next cancellation point.
    const CancelDeferral defer;
    const bool acquiring = worker_.joinable() && !finished_;
    const auto now = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    const auto button = static_cast<PanelButton>(option - OPT_BUTTON_COLOR);
    return buttons_->take(button, static_cast<std::uint64_t>(now), acquiring) ? SANE_TRUE
                                                                               : SANE_FALSE;
}

bool Device::active_unlocked() const
{
    return starting_ ||
           ((state_ == State::ACQUIRING || state_ == State::STREAMING) && !channel_.requested());
}

PlatenGeometry Device::platen_at(std::uint32_t dpi) const
{
    const auto geometry = acquirer_->geometry(dpi);
    if (geometry.dpi != dpi) throw std::logic_error("Acquirer geometry of another resolution");
    return geometry;
}

PixelRect Device::current_rect_unlocked() const
{
    return pixel_rect(platen_at(static_cast<std::uint32_t>(values_[OPT_RESOLUTION])),
                      values_[OPT_TL_X], values_[OPT_TL_Y],
                      values_[OPT_BR_X], values_[OPT_BR_Y]);
}

const SANE_String_Const* Device::mode_names()
{
    static const SANE_String_Const names[] = {SANE_VALUE_SCAN_MODE_COLOR,
                                              SANE_VALUE_SCAN_MODE_GRAY,
                                              SANE_VALUE_SCAN_MODE_LINEART, nullptr};
    return names;
}

void Device::set_threshold_activity_unlocked()
{
    auto& cap = descriptors_[OPT_THRESHOLD].cap;
    const bool bw = mode_unlocked() == ImageMode::BLACK_WHITE;
    if (bw && values_[OPT_ADAPTIVE_THRESHOLD] == SANE_FALSE) cap &= ~SANE_CAP_INACTIVE;
    else cap |= SANE_CAP_INACTIVE;
    auto& adaptive = descriptors_[OPT_ADAPTIVE_THRESHOLD].cap;
    if (bw) adaptive &= ~SANE_CAP_INACTIVE;
    else adaptive |= SANE_CAP_INACTIVE;
}

SANE_Parameters Device::parameters_for(const PixelRect& rect, ImageMode mode)
{
    SANE_Parameters p{};
    p.format = mode == ImageMode::COLOR ? SANE_FRAME_RGB : SANE_FRAME_GRAY;
    p.last_frame = SANE_TRUE;
    p.depth = mode == ImageMode::BLACK_WHITE ? 1 : 8;
    p.pixels_per_line = static_cast<SANE_Int>(rect.width());
    p.lines = static_cast<SANE_Int>(rect.height());
    p.bytes_per_line = static_cast<SANE_Int>(mode_bytes_per_line(mode, rect.width()));
    return p;
}

void Device::fail_start_unlocked(bool log_exception) noexcept
{
    // Log first: releasing the acquirer detaches the persistent log.
    if (log_exception) {
        diagnostics::ExceptionText text;
        text.capture_current(OPTICBOOK4800_SITE);
        logging::log_text(logging::Level::Error, "sane", text.c_str(), "scan not started: ");
    }
    try {
        acquirer_->release();
    } catch (...) {
        diagnostics::ExceptionText text;
        text.capture_current(OPTICBOOK4800_SITE);
        logging::log_text(logging::Level::Error, "sane", text.c_str(), "release failed: ");
    }
    finished_ = true;
    state_ = State::IDLE;
}

void Device::run(PixelRect rect, ImageMode mode, std::uint8_t threshold, std::uint32_t dpi,
                 std::unique_ptr<AdaptiveThreshold> adaptive) noexcept
{
    // No exception may leave this function: it is a thread's entry point, so
    // an escaping one would call std::terminate and kill the frontend with
    // the scanner possibly away from HOME. Every step below therefore either
    // cannot throw or is covered, and the final steps (release the claimed
    // resources, tell the frontend) always run.
    SANE_Status status = SANE_STATUS_IO_ERROR;
    bool published = false;
    bool release_failed = false;
    bool reported = true;   // acquire() reported its own result, with durations
    bool exception_logged = false;   // the failure line is the exception report
    std::string reason;
    const auto notify = [this] {
        changed_.notify_all();
        if (!channel_.notify())
            logging::log_text(logging::Level::Error, "sane", "select fd notification failed");
    };
    unsigned previous_rows = 0;
    PixelRect previous_extent;
    const auto publish = [&](const std::shared_ptr<std::vector<std::uint8_t>>& frame,
                             const PixelRect& extent, unsigned rows, bool complete) {
        if (channel_.requested()) return SANE_STATUS_CANCELLED;
        const auto platen = platen_at(dpi);
        const auto channels = acquired_bytes_per_pixel(mode);
        const auto stride = static_cast<std::size_t>(extent.width())*channels;
        const auto out_stride = mode_bytes_per_line(mode, rect.width());
        if (!extent.valid() || extent.x0 > rect.x0 || extent.y0 > rect.y0 ||
            extent.x1 < rect.x1 || extent.y1 < rect.y1 ||
            extent.x1 > platen.width_px || extent.y1 > platen.height_px ||
            (previous_rows && (extent.x0 != previous_extent.x0 || extent.y0 != previous_extent.y0 ||
                               extent.x1 != previous_extent.x1 || extent.y1 != previous_extent.y1)) ||
            !frame || frame->size() < stride*extent.height() || rows < previous_rows ||
            rows > extent.height() || (complete && rows != extent.height()))
            return SANE_STATUS_IO_ERROR;
        previous_extent = extent;
        const unsigned y0 = rect.y0 - extent.y0, y1 = rect.y1 - extent.y0;

        // Crop and pack each newly presented row in the same allocation.
        // The destination precedes the source; no already published byte
        // or future source row is modified. In 1-bit mode read a whole
        // group of up to eight samples before storing the packed byte.
        const auto end = std::min(rows, y1);
        for (unsigned y = std::max(previous_rows, y0); y < end; ++y) {
            const auto* src = frame->data()+y*stride+(rect.x0-extent.x0)*channels;
            auto* dst = frame->data()+(y-y0)*out_stride;
            if (adaptive) {
                if (channel_.requested()) return SANE_STATUS_CANCELLED;
                // The adaptive ring keeps gray samples alive independently
                // of packing. Only already consumed rows are overwritten.
                adaptive->push(src, frame->data()+adaptive->rows_written()*out_stride);
            } else if (mode == ImageMode::BLACK_WHITE) {
                pack_black_white_row(src, dst, rect.width(), threshold);
            } else if (dst != src) {
                std::memmove(dst, src, out_stride);
            }
        }
        previous_rows = rows;
        // The crop may end long before the raw transfer. Flush its replicated
        // bottom edge now, but only the acquirer's complete flag permits EOF.
        if (adaptive && end == y1) {
            while (adaptive->rows_written() < rect.height()) {
                if (channel_.requested()) return SANE_STATUS_CANCELLED;
                adaptive->finish_row(frame->data()+adaptive->rows_written()*out_stride);
            }
        }
        const auto ready = adaptive ? adaptive->rows_written()*out_stride
                                    : (end > y0 ? (end-y0)*out_stride : 0u);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (channel_.requested()) return SANE_STATUS_CANCELLED;
            if (data_ && data_ != frame) return SANE_STATUS_IO_ERROR;
            data_ = frame;
            const bool wake = (available_ == offset_ && ready > available_) || complete;
            available_ = ready;
            if (complete) {
                state_ = State::STREAMING;
                published = true;
            }
            if (wake) notify();
        }
        return SANE_STATUS_GOOD;
    };

    try {
        try {
            status = acquirer_->acquire(mode, dpi, rect, publish, reason, channel_.flag());
        } catch (const std::bad_alloc&) {
            status = SANE_STATUS_NO_MEM;
            exception_logged = true;
            report_worker_exception("acquisition failed: ", OPTICBOOK4800_SITE);
        } catch (...) {
            // The acquirer reports its own exceptions; this is a failure it
            // did not expect, or an exception that is not a std::exception.
            exception_logged = true;
            report_worker_exception("acquisition failed: ", OPTICBOOK4800_SITE);
        }

        if (!published && status == SANE_STATUS_GOOD) {
            // The acquisition reported success but no frame reached the frontend.
            status = SANE_STATUS_IO_ERROR;
            reason = "no image was published";
            reported = false;
        }

        // The failure lines are written before release(): releasing drops the
        // scanner lock and with it the persistent log.
        if (status != SANE_STATUS_GOOD && status != SANE_STATUS_CANCELLED) {
            // acquire() has already logged its Result line; an exception, or a
            // failure it did not describe, is logged here, once.
            if (!reported && !exception_logged)
                logging::log_text(logging::Level::Error, "sane", reason.c_str(),
                                  "acquisition failed: ");
        }
    } catch (...) {
        // Bookkeeping itself failed (for instance a string could not be built).
        report_worker_exception("acquisition failed: ", OPTICBOOK4800_SITE);
        if (status == SANE_STATUS_GOOD && !published) status = SANE_STATUS_IO_ERROR;
    }

    try {
        acquirer_->release();
    } catch (...) {
        report_worker_exception("release failed: ", OPTICBOOK4800_SITE);
        release_failed = true;
    }

    if (status == SANE_STATUS_CANCELLED)
        logging::log_text(logging::Level::Info, "sane", "acquisition cancelled; scanner released");

    try {
        std::lock_guard<std::mutex> lock(mutex_);
        // A late hardware error is journaled by the acquisition; it must
        // not retroactively destroy the complete frame already delivered.
        if (!published) {
            status_ = status;
            state_ = State::FAILED;
            data_.reset();
            available_ = offset_ = 0;
        }
        discard_cancelled_frame_unlocked();
        // CANCELLED is a normal outcome: the material acquirer reports
        // cancellation only before motion or after successful cleanup.
        values_[OPT_LAST_CYCLE_FAILED] =
            release_failed || (status != SANE_STATUS_GOOD && status != SANE_STATUS_CANCELLED)
                ? SANE_TRUE : SANE_FALSE;
        finished_ = true;
    } catch (...) {
        // The handle's mutex could not be taken: nothing more can be done
        // safely from this thread, but the process must survive.
        report_worker_exception("worker could not publish its final state: ", OPTICBOOK4800_SITE);
    }

    if (published) changed_.notify_all();
    else notify();
}

void Device::report_worker_exception(const char* prefix, const char* file, int line,
                                     const char* function) noexcept
{
    diagnostics::ExceptionText text;
    text.capture_current(file, line, function);
    logging::log_text(logging::Level::Error, "sane", text.c_str(), prefix);
}

void Device::build_descriptors()
{
    auto& n = descriptors_[OPT_NUM_OPTS];
    n.name = "";
    n.title = SANE_TITLE_NUM_OPTIONS;
    n.desc = SANE_DESC_NUM_OPTIONS;
    n.type = SANE_TYPE_INT;
    n.unit = SANE_UNIT_NONE;
    n.size = sizeof(SANE_Word);
    n.cap = SANE_CAP_SOFT_DETECT;
    n.constraint_type = SANE_CONSTRAINT_NONE;

    group(descriptors_[OPT_MODE_GROUP], SANE_TITLE_SCAN_MODE);
    auto& mode = descriptors_[OPT_MODE];
    mode.name = SANE_NAME_SCAN_MODE;
    mode.title = SANE_TITLE_SCAN_MODE;
    mode.desc = SANE_DESC_SCAN_MODE;
    mode.type = SANE_TYPE_STRING;
    mode.unit = SANE_UNIT_NONE;
    std::size_t longest = 0;
    for (auto name = mode_names(); *name; ++name)
        longest = std::max(longest, std::strlen(*name));
    mode.size = static_cast<SANE_Int>(longest + 1);
    mode.cap = SANE_CAP_SOFT_SELECT | SANE_CAP_SOFT_DETECT;
    mode.constraint_type = SANE_CONSTRAINT_STRING_LIST;
    mode.constraint.string_list = mode_names();

    auto& threshold = descriptors_[OPT_THRESHOLD];
    threshold.name = SANE_NAME_THRESHOLD;
    threshold.title = SANE_TITLE_THRESHOLD;
    threshold.desc = SANE_DESC_THRESHOLD;
    threshold.type = SANE_TYPE_INT;
    threshold.unit = SANE_UNIT_NONE;
    threshold.size = sizeof(SANE_Word);
    threshold.cap = SANE_CAP_SOFT_SELECT | SANE_CAP_SOFT_DETECT;
    threshold.constraint_type = SANE_CONSTRAINT_RANGE;
    threshold.constraint.range = &threshold_range_;

    auto& res = descriptors_[OPT_RESOLUTION];
    res.name = SANE_NAME_SCAN_RESOLUTION;
    res.title = SANE_TITLE_SCAN_RESOLUTION;
    res.desc = SANE_DESC_SCAN_RESOLUTION;
    res.type = SANE_TYPE_INT;
    res.unit = SANE_UNIT_DPI;
    res.size = sizeof(SANE_Word);
    res.cap = SANE_CAP_SOFT_SELECT | SANE_CAP_SOFT_DETECT;
    res.constraint_type = SANE_CONSTRAINT_RANGE;
    res.constraint.range = &resolution_range_;

    auto& preview = descriptors_[OPT_PREVIEW];
    preview.name = SANE_NAME_PREVIEW;
    preview.title = SANE_TITLE_PREVIEW;
    preview.desc = SANE_I18N("Preview scan. Acquires the selected area, resolution and "
                             "mode in the same way as a normal scan.");
    preview.type = SANE_TYPE_BOOL;
    preview.unit = SANE_UNIT_NONE;
    preview.size = sizeof(SANE_Word);
    preview.cap = SANE_CAP_SOFT_SELECT | SANE_CAP_SOFT_DETECT;
    preview.constraint_type = SANE_CONSTRAINT_NONE;

    group(descriptors_[OPT_GEOMETRY_GROUP], SANE_I18N("Geometry"));
    coordinate(descriptors_[OPT_TL_X], SANE_NAME_SCAN_TL_X, SANE_TITLE_SCAN_TL_X,
               SANE_DESC_SCAN_TL_X, &x_range_);
    coordinate(descriptors_[OPT_TL_Y], SANE_NAME_SCAN_TL_Y, SANE_TITLE_SCAN_TL_Y,
               SANE_DESC_SCAN_TL_Y, &y_range_);
    coordinate(descriptors_[OPT_BR_X], SANE_NAME_SCAN_BR_X, SANE_TITLE_SCAN_BR_X,
               SANE_DESC_SCAN_BR_X, &x_range_);
    coordinate(descriptors_[OPT_BR_Y], SANE_NAME_SCAN_BR_Y, SANE_TITLE_SCAN_BR_Y,
               SANE_DESC_SCAN_BR_Y, &y_range_);

    group(descriptors_[OPT_SENSOR_GROUP], SANE_TITLE_SENSORS);
    descriptors_[OPT_SENSOR_GROUP].name = SANE_NAME_SENSORS;
    descriptors_[OPT_SENSOR_GROUP].desc = SANE_DESC_SENSORS;
    descriptors_[OPT_SENSOR_GROUP].cap = SANE_CAP_ADVANCED;
    // Names: lower-case, one prefix that a poller can filter on
    // ("^button-"). Delete is a sensor like the others: the backend gives
    // it no scanner action (no cancel, no motor command).
    sensor(descriptors_[OPT_BUTTON_COLOR], "button-color", SANE_I18N("Color button"),
           SANE_I18N("Color scan button (read-only; true once per press)"));
    sensor(descriptors_[OPT_BUTTON_GRAY], "button-gray", SANE_I18N("Gray button"),
           SANE_I18N("Gray scan button (read-only; true once per press)"));
    sensor(descriptors_[OPT_BUTTON_BW], "button-bw", SANE_I18N("B&W button"),
           SANE_I18N("Black & White scan button (read-only; true once per press)"));
    sensor(descriptors_[OPT_BUTTON_DELETE], "button-delete", SANE_I18N("Delete button"),
           SANE_I18N("Delete button (read-only; true once per press; no scanner "
                     "action)"));
    auto& busy = descriptors_[OPT_SCAN_BUSY];
    busy.name = "scan-busy";
    busy.title = SANE_I18N("Scan worker busy");
    busy.desc = SANE_I18N("Read-only software status: acquisition or resource release in progress. "
                          "False does not guarantee hardware health or HOME after an error.");
    busy.type = SANE_TYPE_BOOL;
    busy.unit = SANE_UNIT_NONE;
    busy.size = sizeof(SANE_Word);
    busy.cap = SANE_CAP_SOFT_DETECT | SANE_CAP_ADVANCED;
    busy.constraint_type = SANE_CONSTRAINT_NONE;

    // Append a separate group so existing option indices retain their meaning.
    group(descriptors_[OPT_IMAGE_PROCESSING_GROUP], SANE_I18N("Image processing"));
    auto& adaptive = descriptors_[OPT_ADAPTIVE_THRESHOLD];
    adaptive.name = "adaptive-threshold";
    adaptive.title = SANE_I18N("Adaptive threshold");
    adaptive.desc = SANE_I18N("Use a local adaptive threshold for Lineart instead of the fixed threshold.");
    adaptive.type = SANE_TYPE_BOOL;
    adaptive.unit = SANE_UNIT_NONE;
    adaptive.size = sizeof(SANE_Word);
    adaptive.cap = SANE_CAP_SOFT_SELECT | SANE_CAP_SOFT_DETECT;
    adaptive.constraint_type = SANE_CONSTRAINT_NONE;
    set_threshold_activity_unlocked();

    group(descriptors_[OPT_POWER_GROUP], SANE_I18N("Power management"));
    auto& present = descriptors_[OPT_SCANNER_PRESENT];
    present = busy;
    present.name = "scanner-present";
    present.title = SANE_I18N("Scanner present");
    present.desc = SANE_I18N("USB device is enumerated; does not imply exclusive access or hardware readiness.");
    auto& arm = descriptors_[OPT_STANDBY_ARM];
    arm = present;
    arm.name = "standby-arm";
    arm.title = SANE_I18N("Arm standby timer");
    arm.desc = SANE_I18N("Arm the firmware standby timer at recognized HOME rest; initialize a cold controller without motion if needed. Physical button required after USB disappears.");
    arm.type = SANE_TYPE_BUTTON;
    arm.size = 0;
    // SANE 1.06 §4.2.9 requires SOFT_DETECT whenever SOFT_SELECT is set.
    // BUTTON with size zero still has no value to read or persist.
    arm.cap = SANE_CAP_SOFT_SELECT | SANE_CAP_SOFT_DETECT | SANE_CAP_ADVANCED;
    auto& disarm = descriptors_[OPT_STANDBY_DISARM];
    disarm = arm;
    disarm.name = "standby-disarm";
    disarm.title = SANE_I18N("Disarm standby timer");
    disarm.desc = SANE_I18N("Disarm the firmware standby timer at recognized HOME rest.");
    auto& connection = descriptors_[OPT_SCANNER_CONNECTION];
    connection = present;
    connection.name = "scanner-connection";
    connection.title = SANE_I18N("USB attachment identity");
    connection.desc = SANE_I18N("Zero when absent; a changed identity indicates a new USB attachment.");
    connection.type = SANE_TYPE_INT;
    if (!acquirer_->supports_standby()) {
        present.cap |= SANE_CAP_INACTIVE;
        arm.cap |= SANE_CAP_INACTIVE;
        disarm.cap |= SANE_CAP_INACTIVE;
        connection.cap |= SANE_CAP_INACTIVE;
    }
    group(descriptors_[OPT_CYCLE_STATUS_GROUP], SANE_I18N("Cycle status"));
    auto& failed = descriptors_[OPT_LAST_CYCLE_FAILED];
    failed = busy;
    failed.name = "last-cycle-failed";
    failed.title = SANE_I18N("Last cycle failed");
    failed.desc = SANE_I18N("Read-only outcome of the completed scan worker. True on failure, "
                            "including errors after image delivery; false initially, at new start, "
                            "after success or normal cancellation. Read after scan-busy clears. "
                            "Not a hardware health check.");
}

void Device::sensor(SANE_Option_Descriptor& d, SANE_String_Const name, SANE_String_Const title,
                SANE_String_Const desc) const
{
    d.name = name;
    d.title = title;
    d.desc = desc;
    d.type = SANE_TYPE_BOOL;
    d.unit = SANE_UNIT_NONE;
    d.size = sizeof(SANE_Word);
    d.cap = SANE_CAP_SOFT_DETECT | SANE_CAP_HARD_SELECT | SANE_CAP_ADVANCED;
    if (!buttons_) d.cap |= SANE_CAP_INACTIVE;
    d.constraint_type = SANE_CONSTRAINT_NONE;
}

void Device::group(SANE_Option_Descriptor& d, SANE_String_Const title)
{
    d.name = "";
    d.title = title;
    d.desc = "";
    d.type = SANE_TYPE_GROUP;
    d.unit = SANE_UNIT_NONE;
    d.size = 0;
    d.cap = 0;
    d.constraint_type = SANE_CONSTRAINT_NONE;
}

void Device::coordinate(SANE_Option_Descriptor& d, SANE_String_Const name,
                           SANE_String_Const title, SANE_String_Const desc,
                           const SANE_Range* range)
{
    d.name = name;
    d.title = title;
    d.desc = desc;
    d.type = SANE_TYPE_FIXED;
    d.unit = SANE_UNIT_MM;
    d.size = sizeof(SANE_Word);
    d.cap = SANE_CAP_SOFT_SELECT | SANE_CAP_SOFT_DETECT;
    d.constraint_type = SANE_CONSTRAINT_RANGE;
    d.constraint.range = range;
}

} // namespace saneapi
} // namespace opticbook4800
