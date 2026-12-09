// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * @file
 * @brief Unit tests: scan-area geometry and the SANE handle contract.
 *
 * No USB, no simulator: the Device is driven with fake Acquirers that
 * deliver a known aligned image, block on demand, refuse or fail. The
 * integration with the real SANE `dll`, scanimage and the synthetic GL845
 * is covered separately by tests/test_sane_backend.py.
 */
#include "../../sane/standalone/opticbook4800_sane_device.h"
#include "frame_reference.h"

#include <cstdio>
#include <cstdlib>
#include <functional>
#include <sys/select.h>

using namespace opticbook4800;
using namespace opticbook4800::saneapi;

namespace {

int failures = 0;

/** Process-lifetime channel, as in the backend (opened once in main()). */
CancelChannel g_channel;
void check(bool ok, const char* what)
{
    if (!ok) {
        std::fprintf(stderr, "FAILED: %s\n", what);
        ++failures;
    }
}

// A small platen keeps the exhaustive checks fast; the real one is tested too.
constexpr PlatenGeometry kSmall{40, 30, 300};

std::uint8_t pixel(std::uint32_t row, std::uint32_t x, unsigned c)
{
    return static_cast<std::uint8_t>((row * 31u + x * 7u + c * 101u) & 0xff);
}

/** Hardware gray frame of the fake: deliberately unrelated to pixel(). */
std::uint8_t gray_pixel(std::uint32_t row, std::uint32_t x)
{
    return static_cast<std::uint8_t>((row * 13u + x * 29u + 5u) & 0xff);
}

std::vector<std::uint8_t> gray_image_of(const PlatenGeometry& platen)
{
    std::vector<std::uint8_t> image;
    for (std::uint32_t y = 0; y < platen.height_px; ++y)
        for (std::uint32_t x = 0; x < platen.width_px; ++x) image.push_back(gray_pixel(y, x));
    return image;
}

std::vector<std::uint8_t> image_of(const PlatenGeometry& platen)
{
    std::vector<std::uint8_t> image;
    for (std::uint32_t y = 0; y < platen.height_px; ++y)
        for (std::uint32_t x = 0; x < platen.width_px; ++x)
            for (unsigned c = 0; c < 3; ++c) image.push_back(pixel(y, x, c));
    return image;
}

void test_geometry()
{
    const auto full = full_platen_geometry(300);
    check(max_fixed_mm(full.width_px, full.dpi) == 14149222, "max x fixed (215.9 mm)");
    // The Windows page: 11.7 in (3510 lines at 300 dpi), page_lines().
    check(full.height_px == 3510 && page_lines(300) == 3510 && page_lines(600) == 7020,
          "Windows page lines");
    check(max_fixed_mm(full.height_px, full.dpi) == 19475988, "max y fixed (297.18 mm)");
    // Every pixel edge survives the round trip px -> mm -> px.
    for (std::uint32_t p = 0; p <= full.height_px; ++p) {
        const auto mm = max_fixed_mm(p, full.dpi);
        if (pixel_edge(mm, full.dpi, full.height_px) != p) {
            check(false, "pixel edge round trip");
            break;
        }
    }
    // Monotonic, clamped, nearest rounding at half a pixel.
    std::uint32_t previous = 0;
    for (std::int32_t mm = -200000; mm <= 20000000; mm += 977) {
        const auto px = pixel_edge(mm, full.dpi, full.height_px);
        if (px < previous || px > full.height_px) { check(false, "monotonic/clamped"); break; }
        previous = px;
    }
    const std::int32_t one_px = max_fixed_mm(1, 300);            // 0.0847 mm
    check(pixel_edge(one_px / 2 - 1, 300, 100) == 0 && pixel_edge(one_px / 2 + 1, 300, 100) == 1,
          "half-pixel rounding");
    check(pixel_edge(SANE_FIX(25.4), 300, 3511) == 300, "one inch is 300 px");
    check(pixel_edge(SANE_FIX(-5.0), 300, 3511) == 0, "negative clamps to 0");
    // Full surface and degenerate rectangles.
    const auto all = pixel_rect(full, 0, 0, max_fixed_mm(2550, 300), max_fixed_mm(3510, 300));
    check(all.valid() && all.width() == 2550 && all.height() == 3510, "full rectangle");
    check(!pixel_rect(full, SANE_FIX(50), 0, SANE_FIX(10), SANE_FIX(10)).valid(), "reversed x");
    check(!pixel_rect(full, 0, SANE_FIX(50), SANE_FIX(10), SANE_FIX(10)).valid(), "reversed y");
    check(!pixel_rect(full, SANE_FIX(10), 0, SANE_FIX(10.01), SANE_FIX(10)).valid(),
          "sub-pixel width");
    check(pixel_rect(full, SANE_FIX(10), 0, SANE_FIX(10.1), SANE_FIX(10)).width() == 1,
          "one-pixel width");
    // Crop correctness on every rectangle of the small platen.
    const auto image = image_of(kSmall);
    unsigned rectangles = 0;
    for (std::uint32_t x0 = 0; x0 < kSmall.width_px; x0 += 3)
        for (std::uint32_t x1 = x0 + 1; x1 <= kSmall.width_px; x1 += 4)
            for (std::uint32_t y0 = 0; y0 < kSmall.height_px; y0 += 5)
                for (std::uint32_t y1 = y0 + 1; y1 <= kSmall.height_px; y1 += 6) {
                    PixelRect r;
                    r.x0 = x0; r.x1 = x1; r.y0 = y0; r.y1 = y1;
                    auto out = image;   // the complete-frame reference crop
                    crop_frame_in_place(out, kSmall, r, 3);
                    bool ok = out.size() == r.width() * 3u * r.height();
                    std::size_t i = 0;
                    for (std::uint32_t y = y0; ok && y < y1; ++y)
                        for (std::uint32_t x = x0; ok && x < x1; ++x)
                            for (unsigned c = 0; ok && c < 3; ++c) ok = out[i++] == pixel(y, x, c);
                    if (!ok) { check(false, "crop content"); return; }
                    ++rectangles;
                }
    check(rectangles > 1000, "crop rectangles tested");
    bool threw = false;
    try { PixelRect bad; auto copy = image; crop_frame_in_place(copy, kSmall, bad, 3); }
    catch (const std::invalid_argument&) { threw = true; }
    check(threw, "invalid crop refused");
    threw = false;
    try { PixelRect r; r.x1 = 1; r.y1 = 1; std::vector<std::uint8_t> five(5); crop_frame_in_place(five, kSmall, r, 3); }
    catch (const std::invalid_argument&) { threw = true; }
    check(threw, "wrong image size refused");
}

/** Fake surfaces: 600 dpi is deliberately not twice the 300-dpi one. */
PlatenGeometry fake_geometry(std::uint32_t dpi)
{
    if (dpi == 600) return PlatenGeometry{2 * kSmall.width_px, 2 * kSmall.height_px - 1, 600};
    if (dpi == 1200) return PlatenGeometry{4 * kSmall.width_px, 4 * kSmall.height_px - 3, 1200};
    if (dpi == 100 || dpi == 200)
        return {kSmall.width_px / 3 * (dpi / 100), kSmall.height_px / 3 * (dpi / 100), dpi};
    return {kSmall.width_px*dpi/300u, kSmall.height_px*dpi/300u, dpi};
}

/** Fake hardware side with scripted behaviour. */
struct FakeState {
    std::mutex mutex;
    std::condition_variable cv;
    bool hold = false;               // acquire() blocks while true
    bool hold_return = false;        // pause after delivering image, before release
    bool returning = false;
    SANE_Status return_status = SANE_STATUS_GOOD;
    std::weak_ptr<std::vector<std::uint8_t>> last_frame;
    bool inside = false;
    unsigned prepares = 0, acquisitions = 0, releases = 0;
    SANE_Status prepare_status = SANE_STATUS_GOOD;
    SANE_Status acquire_status = SANE_STATUS_GOOD;
    std::vector<ImageMode> modes;    // mode of each acquire() call
    std::vector<std::uint32_t> dpis; // resolution of each acquire() call
};

class FakeAcquirer final : public Acquirer {
public:
    explicit FakeAcquirer(FakeState& state, ButtonEventSource* buttons = nullptr)
        : state_(state), buttons_(buttons) {}
    ButtonEventSource* buttons() override { return buttons_; }
    PlatenGeometry geometry(std::uint32_t dpi) const override { return fake_geometry(dpi); }
    // The miniature synthetic platen intentionally exercises sub-pixel-sized
    // test frames; the real minimum is covered by the standard loader tests.
    std::int64_t minimum_selection_fixed() const override { return 0; }
    SANE_Status prepare(std::string& reason) override
    {
        std::lock_guard<std::mutex> lock(state_.mutex);
        ++state_.prepares;
        reason = "scripted refusal";
        return state_.prepare_status;
    }
    SANE_Status acquire(ImageMode mode, std::uint32_t dpi, const PixelRect&, const FramePublisher& publish,
                        std::string& reason, const std::atomic<bool>&) override
    {
        std::unique_lock<std::mutex> lock(state_.mutex);
        ++state_.acquisitions;
        state_.modes.push_back(mode);
        state_.dpis.push_back(dpi);
        state_.inside = true;
        state_.cv.notify_all();
        state_.cv.wait(lock, [this]() { return !state_.hold; });
        state_.inside = false;
        reason = "scripted failure";
        if (state_.acquire_status == SANE_STATUS_GOOD)
        {
            const auto platen = fake_geometry(dpi);
            auto frame = mode == ImageMode::COLOR ? image_of(platen) : gray_image_of(platen);
            const auto shared = std::make_shared<std::vector<std::uint8_t>>(std::move(frame));
            state_.last_frame = shared;
            lock.unlock();
            const auto result = publish(shared,
                                        PixelRect(0, 0, platen.width_px, platen.height_px), platen.height_px, true);
            lock.lock();
            state_.returning = true;
            state_.cv.notify_all();
            state_.cv.wait(lock, [this] { return !state_.hold_return; });
            state_.returning = false;
            return state_.return_status == SANE_STATUS_GOOD ? result : state_.return_status;
        }
        return state_.acquire_status;
    }
    void release() override
    {
        std::lock_guard<std::mutex> lock(state_.mutex);
        ++state_.releases;
    }
private:
    FakeState& state_;
    ButtonEventSource* buttons_;
};

/** Synthetic endpoint: returns the scripted reads in order, then NONE. */
class ScriptedButtons final : public ButtonEventSource {
public:
    ButtonRead read_event(unsigned timeout_ms) override
    {
        std::lock_guard<std::mutex> lock(mutex);
        ++reads;
        if (timeout_ms != kButtonReadTimeoutMs) bad_timeout = true;
        if (script.empty()) return ButtonRead();
        const ButtonRead next = script.front();
        script.erase(script.begin());
        return next;
    }
    void push(ButtonRead::Kind kind, std::uint8_t code = 0, unsigned connection = 0)
    {
        std::lock_guard<std::mutex> lock(mutex);
        ButtonRead read;
        read.kind = kind;
        read.code = code;
        read.connection = connection;
        read.detail = "scripted";
        script.push_back(read);
    }
    void event(std::uint8_t code) { push(ButtonRead::Kind::EVENT, code); }
    unsigned count()
    {
        std::lock_guard<std::mutex> lock(mutex);
        return reads;
    }
    std::mutex mutex;
    std::vector<ButtonRead> script;
    unsigned reads = 0;
    bool bad_timeout = false;
};

std::vector<std::string> button_log;
void record_log(const std::string& line) { button_log.push_back(line); }
bool logged(const char* text)
{
    for (const auto& line : button_log)
        if (line.find(text) != std::string::npos) return true;
    return false;
}

void set_area(Device& d, double tlx, double tly, double brx, double bry)
{
    SANE_Word v;
    v = SANE_FIX(tlx); d.control(OPT_TL_X, SANE_ACTION_SET_VALUE, &v, nullptr);
    v = SANE_FIX(tly); d.control(OPT_TL_Y, SANE_ACTION_SET_VALUE, &v, nullptr);
    v = SANE_FIX(brx); d.control(OPT_BR_X, SANE_ACTION_SET_VALUE, &v, nullptr);
    v = SANE_FIX(bry); d.control(OPT_BR_Y, SANE_ACTION_SET_VALUE, &v, nullptr);
}

std::vector<std::uint8_t> read_all(Device& d, SANE_Int chunk, SANE_Status* end = nullptr)
{
    std::vector<std::uint8_t> out;
    std::vector<SANE_Byte> buffer(static_cast<std::size_t>(chunk));
    for (;;) {
        SANE_Int got = -1;
        const SANE_Status s = d.read(buffer.data(), chunk, &got);
        if (s != SANE_STATUS_GOOD) { if (end) *end = s; return out; }
        out.insert(out.end(), buffer.begin(), buffer.begin() + got);
    }
}

void test_device_contract()
{
    FakeState state;
    Device d(std::unique_ptr<Acquirer>(new FakeAcquirer(state)), g_channel);
    SANE_Int fd;
    SANE_Byte byte;
    SANE_Int got;
    check(d.select_fd(&fd) == SANE_STATUS_INVAL, "select fd before start");
    check(d.set_io_mode(SANE_TRUE) == SANE_STATUS_INVAL, "io mode before start");
    check(d.read(&byte, 1, &got) == SANE_STATUS_INVAL && got == 0, "read before start");
    check(d.descriptor(-1) == nullptr && d.descriptor(NUM_OPTIONS) == nullptr, "descriptor range");
    SANE_Word word = 0;
    check(d.control(OPT_GEOMETRY_GROUP, SANE_ACTION_GET_VALUE, &word, nullptr) ==
          SANE_STATUS_INVAL, "group has no value");
    check(d.control(OPT_TL_X, SANE_ACTION_SET_AUTO, &word, nullptr) == SANE_STATUS_INVAL,
          "no automatic values");
    check(d.control(OPT_NUM_OPTS, SANE_ACTION_SET_VALUE, &word, nullptr) == SANE_STATUS_INVAL,
          "option count is read-only");
    SANE_Word preview = 2;
    check(d.control(OPT_PREVIEW, SANE_ACTION_SET_VALUE, &preview, nullptr) == SANE_STATUS_INVAL,
          "preview must be a SANE_Bool");

    // Full surface by default, then a crop; exact content in 1-byte reads.
    SANE_Parameters p{};
    d.parameters(&p);
    check(p.pixels_per_line == 40 && p.lines == 30 && p.bytes_per_line == 120 &&
          p.format == SANE_FRAME_RGB && p.depth == 8 && p.last_frame, "default parameters");
    const double mm = 25.4 / 300.0;
    set_area(d, 3 * mm, 4 * mm, 13 * mm, 29 * mm);
    d.parameters(&p);
    check(p.pixels_per_line == 10 && p.lines == 25, "crop parameters");
    check(d.start() == SANE_STATUS_GOOD, "start");
    SANE_Status end = SANE_STATUS_GOOD;
    const auto out = read_all(d, 1, &end);
    check(end == SANE_STATUS_EOF && out.size() == 10u * 3u * 25u, "exact length then EOF");
    bool same = true;
    for (std::size_t i = 0; i < out.size(); ++i) {
        const std::size_t line = i / 30, in_line = i % 30;
        same = same && out[i] == pixel(4 + static_cast<std::uint32_t>(line),
                                       3 + static_cast<std::uint32_t>(in_line / 3),
                                       static_cast<unsigned>(in_line % 3));
    }
    check(same, "crop content via read");
    check(d.read(&byte, 1, &got) == SANE_STATUS_EOF, "EOF is stable");
    d.parameters(&p);
    check(p.pixels_per_line == 10, "parameters kept until cancel");
    d.cancel();                                         // as XSane after EOF
    set_area(d, 0, 0, 2 * mm, 2 * mm);
    d.parameters(&p);
    check(p.pixels_per_line == 2 && p.lines == 2, "parameters follow options after cancel");

    // Refusal in prepare(): status forwarded, acquire() never called.
    state.prepare_status = SANE_STATUS_ACCESS_DENIED;
    const unsigned acquisitions = state.acquisitions;
    check(d.start() == SANE_STATUS_ACCESS_DENIED && state.acquisitions == acquisitions,
          "prepare refusal");
    check(d.read(&byte, 1, &got) == SANE_STATUS_INVAL, "no frame after refusal");
    state.prepare_status = SANE_STATUS_GOOD;

    // Empty rectangle: INVAL before prepare().
    const unsigned prepares = state.prepares;
    set_area(d, 5 * mm, 5 * mm, 5 * mm, 9 * mm);
    check(d.start() == SANE_STATUS_INVAL && state.prepares == prepares, "empty rectangle");

    // Failure after prepare(): the status persists for the frame.
    set_area(d, 0, 0, 40 * mm, 30 * mm);
    state.acquire_status = SANE_STATUS_IO_ERROR;
    check(d.start() == SANE_STATUS_GOOD, "start of failing frame");
    check(d.read(&byte, 1, &got) == SANE_STATUS_IO_ERROR &&
          d.read(&byte, 1, &got) == SANE_STATUS_IO_ERROR, "I/O error persists");
    d.cancel();
    state.acquire_status = SANE_STATUS_GOOD;
    check(state.releases == state.acquisitions, "release after every acquisition");
}

void test_concurrency_and_cancel()
{
    FakeState state;
    std::unique_ptr<Device> d(new Device(std::unique_ptr<Acquirer>(new FakeAcquirer(state)), g_channel));
    const auto* busy = d->descriptor(OPT_SCAN_BUSY);
    check(busy && std::strcmp(busy->name, "scan-busy") == 0 &&
          busy->type == SANE_TYPE_BOOL && !SANE_OPTION_IS_SETTABLE(busy->cap), "busy descriptor");
    SANE_Word busy_value = SANE_TRUE;
    check(d->control(OPT_SCAN_BUSY, SANE_ACTION_GET_VALUE, &busy_value, nullptr) == SANE_STATUS_GOOD &&
          busy_value == SANE_FALSE, "idle status");
    check(d->control(OPT_SCAN_BUSY, SANE_ACTION_SET_VALUE, &busy_value, nullptr) == SANE_STATUS_INVAL,
          "busy read-only");
    state.hold = true;
    check(d->start() == SANE_STATUS_GOOD, "start held acquisition");
    {
        std::unique_lock<std::mutex> lock(state.mutex);
        state.cv.wait(lock, [&]() { return state.inside; });
    }
    // Non-blocking read and select while the hardware runs.
    SANE_Int fd = -1, got = -1;
    SANE_Byte byte;
    check(d->set_io_mode(SANE_TRUE) == SANE_STATUS_GOOD && d->select_fd(&fd) == SANE_STATUS_GOOD,
          "non-blocking mode");
    check(d->read(&byte, 1, &got) == SANE_STATUS_GOOD && got == 0, "no data yet");
    fd_set set;
    FD_ZERO(&set);
    FD_SET(fd, &set);
    timeval tv{0, 50000};
    check(select(fd + 1, &set, nullptr, nullptr, &tv) == 0, "fd not readable during acquisition");
    SANE_Word v = SANE_FIX(1.0);
    check(d->control(OPT_TL_X, SANE_ACTION_SET_VALUE, &v, nullptr) == SANE_STATUS_DEVICE_BUSY,
          "options refused during a frame");
    // Cancellation wakes select immediately, without releasing the worker.
    d->cancel();
    d->cancel();
    FD_ZERO(&set);
    FD_SET(fd, &set);
    tv = {0, 0};
    check(select(fd + 1, &set, nullptr, nullptr, &tv) == 1, "cancel wakes select");
    check(d->read(&byte, 1, &got) == SANE_STATUS_CANCELLED, "cancelled read");
    check(d->acquiring(), "worker still owns resources after cancellation");
    check(d->control(OPT_SCAN_BUSY, SANE_ACTION_GET_VALUE, &busy_value, nullptr) == SANE_STATUS_GOOD &&
          busy_value == SANE_TRUE, "busy after cancelled read");
    // A second cancellation interrupts a pending start without clearing
    // the first worker's flag or staging another acquisition.
    std::atomic<bool> returned{false};
    SANE_Status pending_status = SANE_STATUS_INVAL;
    std::thread pending([&] {
        pending_status = d->start();
        returned.store(true);
    });
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (d->control(OPT_TL_X, SANE_ACTION_SET_VALUE, &v, nullptr) != SANE_STATUS_DEVICE_BUSY &&
           std::chrono::steady_clock::now() < deadline) std::this_thread::yield();
    check(!returned.load() && g_channel.requested(), "pending start erased old cancellation");
    d->cancel();
    const auto cancel_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!returned.load() && std::chrono::steady_clock::now() < cancel_deadline)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    check(returned.load(), "pending start did not return before cleanup");
    // Release the fake worker on test failure too, to avoid a hung test.
    if (!returned.load()) {
        std::lock_guard<std::mutex> lock(state.mutex);
        state.hold = false;
        state.cv.notify_all();
    }
    pending.join();
    {
        std::lock_guard<std::mutex> lock(state.mutex);
        check(pending_status == SANE_STATUS_CANCELLED && g_channel.requested() &&
              state.prepares == 1, "cancelled wait started a new acquisition");
    }
    // Closing waits for the acquisition (released from another thread).
    std::thread releaser([&]() {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        std::lock_guard<std::mutex> lock(state.mutex);
        state.hold = false;
        state.cv.notify_all();
    });
    const auto before = std::chrono::steady_clock::now();
    d.reset();                                           // sane_close()
    const auto waited = std::chrono::steady_clock::now() - before;
    releaser.join();
    check(waited >= std::chrono::milliseconds(150) && !state.inside &&
          state.releases == state.acquisitions, "close waited for the acquisition");

    // Blocking read waits for completion; select becomes readable after.
    Device e(std::unique_ptr<Acquirer>(new FakeAcquirer(state)), g_channel);
    state.hold = true;
    check(e.start() == SANE_STATUS_GOOD, "start blocking frame");
    std::thread later([&]() {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        std::lock_guard<std::mutex> lock(state.mutex);
        state.hold = false;
        state.cv.notify_all();
    });
    check(e.read(&byte, 1, &got) == SANE_STATUS_GOOD && got == 1 && byte == pixel(0, 0, 0),
          "blocking read waits for data");
    later.join();
    check(e.select_fd(&fd) == SANE_STATUS_GOOD, "select fd");
    FD_ZERO(&set);
    FD_SET(fd, &set);
    tv = timeval{1, 0};
    check(select(fd + 1, &set, nullptr, nullptr, &tv) == 1, "fd readable when data is ready");
    // A new start resets the frame, its io mode and the fd notification.
    e.cancel();
    check(e.start() == SANE_STATUS_GOOD, "restart");
    SANE_Status end = SANE_STATUS_GOOD;
    const auto all = read_all(e, 7);
    check(all.size() == 40u * 30u * 3u, "second frame complete");
    (void)end;
}

void test_publication_before_return()
{
    FakeState state;
    state.hold_return = true;
    ScriptedButtons buttons;
    std::unique_ptr<Device> d(new Device(std::unique_ptr<Acquirer>(new FakeAcquirer(state, &buttons)), g_channel));
    SANE_Word failed = SANE_TRUE;
    check(d->control(OPT_LAST_CYCLE_FAILED, SANE_ACTION_GET_VALUE, &failed, nullptr) == SANE_STATUS_GOOD &&
          failed == SANE_FALSE, "no failure before first cycle");
    check(d->control(OPT_LAST_CYCLE_FAILED, SANE_ACTION_SET_VALUE, &failed, nullptr) == SANE_STATUS_INVAL,
          "cycle outcome read-only");
    check(d->start() == SANE_STATUS_GOOD, "early publication start");
    SANE_Int fd = -1, got = 0;
    SANE_Byte byte = 0;
    check(d->select_fd(&fd) == SANE_STATUS_GOOD, "early select fd");
    fd_set set;
    FD_ZERO(&set);
    FD_SET(fd, &set);
    timeval tv{2, 0};
    check(select(fd + 1, &set, nullptr, nullptr, &tv) == 1,
          "select did not wake before HOME");
    check(d->read(&byte, 1, &got) == SANE_STATUS_GOOD && got == 1 &&
          d->start() == SANE_STATUS_DEVICE_BUSY, "unread frame overwritten");
    SANE_Status end;
    const auto remainder = read_all(*d, 31, &end);
    check(remainder.size() + 1 == 40u * 30u * 3u && end == SANE_STATUS_EOF &&
          d->acquiring(), "EOF did not precede release");
    SANE_Word activity = SANE_FALSE;
    check(d->control(OPT_SCAN_BUSY, SANE_ACTION_GET_VALUE, &activity, nullptr) == SANE_STATUS_GOOD &&
          activity == SANE_TRUE && buttons.count() == 0, "busy during HOME without sensor access");
    SANE_Word button = -1;
    check(d->control(OPT_BUTTON_COLOR, SANE_ACTION_GET_VALUE, &button, nullptr) == SANE_STATUS_GOOD &&
          button == SANE_FALSE && buttons.count() == 0, "button polled during HOME return");
    d->cancel(); // normal SANE frontend call after EOF
    std::atomic<bool> restarted{false};
    SANE_Status next = SANE_STATUS_INVAL;
    std::thread restart([&] {
        next = d->start();
        restarted.store(true);
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    check(!restarted.load(), "next start did not wait for return");
    {
        std::lock_guard<std::mutex> lock(state.mutex);
        check(state.releases == 0 && state.prepares == 1, "resources released before HOME");
        state.hold_return = false;
        state.cv.notify_all();
    }
    restart.join();
    check(next == SANE_STATUS_GOOD && read_all(*d, 31, &end).size() == 40u * 30u * 3u &&
          end == SANE_STATUS_EOF, "next page could not start after return");
    while (d->acquiring()) std::this_thread::yield();
    check(d->control(OPT_SCAN_BUSY, SANE_ACTION_GET_VALUE, &activity, nullptr) == SANE_STATUS_GOOD &&
          activity == SANE_FALSE, "idle after resource release");
    check(d->control(OPT_LAST_CYCLE_FAILED, SANE_ACTION_GET_VALUE, &failed, nullptr) == SANE_STATUS_GOOD &&
          failed == SANE_FALSE, "successful cycle");
    // Cancel a pending start waiting for the previous published frame's
    // return; it must not stage a new page after that cancellation.
    {
        std::lock_guard<std::mutex> lock(state.mutex);
        state.hold_return = true;
    }
    check(d->start() == SANE_STATUS_GOOD &&
          read_all(*d, 31, &end).size() == 40u * 30u * 3u && end == SANE_STATUS_EOF,
          "frame before waiting-start cancellation");
    restarted.store(false);
    std::thread pending([&] { next = d->start(); restarted.store(true); });
    SANE_Word zero = 0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (d->control(OPT_TL_X, SANE_ACTION_SET_VALUE, &zero, nullptr) != SANE_STATUS_DEVICE_BUSY &&
           std::chrono::steady_clock::now() < deadline) std::this_thread::yield();
    d->cancel();
    const auto cancel_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!restarted.load() && std::chrono::steady_clock::now() < cancel_deadline)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    check(restarted.load(), "waiting start did not cancel before HOME");
    {
        std::lock_guard<std::mutex> lock(state.mutex);
        state.hold_return = false;
        state.cv.notify_all();
    }
    pending.join();
    check(next == SANE_STATUS_CANCELLED && state.prepares == 3,
          "cancellation lost while next start waited");
    // Cancelling the pending start returns before the old worker releases.
    // Do not close its return gate again until that worker has left it.
    while (d->acquiring()) std::this_thread::yield();
    // A failure after publication leaves the data readable.
    {
        std::lock_guard<std::mutex> lock(state.mutex);
        state.return_status = SANE_STATUS_IO_ERROR;
        state.hold_return = true;
    }
    check(d->start() == SANE_STATUS_GOOD, "late error frame start without cancel after EOF");
    check(d->read(&byte, 1, &got) == SANE_STATUS_GOOD && got == 1, "late error first byte");
    {
        std::lock_guard<std::mutex> lock(state.mutex);
        state.hold_return = false;
        state.cv.notify_all();
    }
    check(read_all(*d, 31, &end).size() + 1 == 40u * 30u * 3u &&
          end == SANE_STATUS_EOF, "late error destroyed published frame");
    while (d->acquiring()) std::this_thread::yield();
    check(d->control(OPT_LAST_CYCLE_FAILED, SANE_ACTION_GET_VALUE, &failed, nullptr) == SANE_STATUS_GOOD &&
          failed == SANE_TRUE, "late error invisible after release");
    d.reset();
}

void test_cancelled_frame_lifetime()
{
    FakeState state;
    Device d(std::unique_ptr<Acquirer>(new FakeAcquirer(state)), g_channel);
    for (unsigned scenario = 0; scenario != 3; ++scenario) {
        {
            std::lock_guard<std::mutex> lock(state.mutex);
            state.hold_return = true;
            state.return_status = scenario == 0 ? SANE_STATUS_CANCELLED : SANE_STATUS_GOOD;
        }
        check(d.start() == SANE_STATUS_GOOD, "retention scan start");
        SANE_Byte byte;
        SANE_Int got;
        check(d.read(&byte, 1, &got) == SANE_STATUS_GOOD && got == 1, "retention first byte");
        {
            std::unique_lock<std::mutex> lock(state.mutex);
            state.cv.wait(lock, [&] { return state.returning; });
            check(!state.last_frame.expired(), "frame not published");
        }
        if (scenario == 0) d.cancel(); // No read or option call after this request.
        {
            std::lock_guard<std::mutex> lock(state.mutex);
            state.hold_return = false;
            state.cv.notify_all();
        }
        while (d.acquiring()) std::this_thread::yield();
        if (scenario != 0) {
            check(!state.last_frame.expired(), "unread frame was prematurely released");
            d.cancel(); // Worker has already ended.
            if (scenario == 1)
                check(d.read(&byte, 1, &got) == SANE_STATUS_CANCELLED && got == 0,
                      "cancelled read did not preserve status");
            else {
                SANE_Word busy = SANE_TRUE;
                check(d.control(OPT_SCAN_BUSY, SANE_ACTION_GET_VALUE, &busy, nullptr) == SANE_STATUS_GOOD &&
                      busy == SANE_FALSE, "cancel-and-poll idle");
            }
        }
        check(state.last_frame.expired(), "cancelled frame retained");
        SANE_Word failed = SANE_TRUE;
        check(d.control(OPT_LAST_CYCLE_FAILED, SANE_ACTION_GET_VALUE, &failed, nullptr) == SANE_STATUS_GOOD &&
              failed == SANE_FALSE, "normal cancellation reported as failure");
    }
}

/** Independent model of a Gray or Lineart frame of the fake gray image. */
std::vector<std::uint8_t> mode_model(std::uint32_t x0, std::uint32_t y0, std::uint32_t w,
                                     std::uint32_t h, bool black_white, unsigned threshold)
{
    std::vector<std::uint8_t> out;
    for (std::uint32_t y = y0; y < y0 + h; ++y) {
        if (!black_white) {
            for (std::uint32_t x = x0; x < x0 + w; ++x) out.push_back(gray_pixel(y, x));
            continue;
        }
        for (std::uint32_t byte = 0; byte < (w + 7) / 8; ++byte) {
            unsigned bits = 0;
            for (unsigned bit = 0; bit < 8; ++bit) {
                const std::uint32_t x = byte * 8 + bit;
                // SANE depth 1: 1 = black; MSB = leftmost; padding white (0).
                if (x < w && gray_pixel(y, x0 + x) < threshold) bits |= 0x80u >> bit;
            }
            out.push_back(static_cast<std::uint8_t>(bits));
        }
    }
    return out;
}

SANE_Int set_mode(Device& d, const char* name, SANE_Status expected, const char* what)
{
    SANE_Int info = -1;
    std::vector<char> value(name, name + std::strlen(name) + 1);
    check(d.control(OPT_MODE, SANE_ACTION_SET_VALUE, value.data(), &info) == expected, what);
    return info;
}

// Gray and Lineart from the hardware gray acquisition (synthetic fake
// frames; expected values from the independent model above).
void test_modes()
{
    // Pure conversion: sizes, packing, threshold boundaries.
    std::vector<std::uint8_t> gray8;
    for (unsigned x = 0; x < 9; ++x)
        gray8.push_back(static_cast<std::uint8_t>(x == 8 ? 128 : 127 + x)); // 127..134, 128
    const auto bw = render_black_white(gray8, 9, 1, kDefaultBlackWhiteThreshold);
    // Samples 127,128 black; 129.. white; ninth pixel 128 black in byte 2 MSB.
    check(bw.size() == 2 && bw[0] == 0xC0 && bw[1] == 0x80, "black & white default threshold 129");
    check(render_black_white(gray8, 9, 1, 0) == std::vector<std::uint8_t>(2, 0),
          "threshold 0 is all white");
    check(render_black_white(gray8, 9, 1, 255) ==
          std::vector<std::uint8_t>{0xff, 0x80}, "threshold 255: only 255 is white");
    std::vector<std::uint8_t> rgb(27, 7);
    check(acquired_bytes_per_pixel(ImageMode::COLOR) == 3 &&
          acquired_bytes_per_pixel(ImageMode::GRAY) == 1 &&
          acquired_bytes_per_pixel(ImageMode::BLACK_WHITE) == 1, "acquired pixel sizes");
    check(mode_bytes_per_line(ImageMode::BLACK_WHITE, 1) == 1 &&
          mode_bytes_per_line(ImageMode::BLACK_WHITE, 8) == 1 &&
          mode_bytes_per_line(ImageMode::BLACK_WHITE, 9) == 2 &&
          mode_bytes_per_line(ImageMode::GRAY, 9) == 9 &&
          mode_bytes_per_line(ImageMode::COLOR, 9) == 27, "bytes per line");
    bool threw = false;
    try { render_black_white(rgb, 9, 1, 0); }    // RGB where gray is expected
    catch (const std::invalid_argument&) { threw = true; }
    check(threw, "size mismatch refused");
    PixelRect cell;
    cell.x0 = 2; cell.x1 = 5; cell.y0 = 0; cell.y1 = 1;
    threw = false;
    try { auto copy = gray8; crop_frame_in_place(copy, PlatenGeometry{9, 1, 300}, cell, 2); }
    catch (const std::invalid_argument&) { threw = true; }
    check(threw, "unsupported pixel size refused");
    auto gray_crop = gray8;
    crop_frame_in_place(gray_crop, PlatenGeometry{9, 1, 300}, cell, 1);
    check(gray_crop == std::vector<std::uint8_t>{129, 130, 131}, "gray crop");

    FakeState state;
    Device d(std::unique_ptr<Acquirer>(new FakeAcquirer(state)), g_channel);
    const auto* mode = d.descriptor(OPT_MODE);
    const auto* list = mode->constraint.string_list;
    check(list && !std::strcmp(list[0], SANE_VALUE_SCAN_MODE_COLOR) &&
          !std::strcmp(list[1], SANE_VALUE_SCAN_MODE_GRAY) &&
          !std::strcmp(list[2], "Lineart") && list[3] == nullptr &&
          mode->size == static_cast<SANE_Int>(std::strlen("Lineart") + 1),
          "mode list");
    const auto* threshold = d.descriptor(OPT_THRESHOLD);
    check(!std::strcmp(threshold->name, SANE_NAME_THRESHOLD) && threshold->type == SANE_TYPE_INT &&
          threshold->constraint_type == SANE_CONSTRAINT_RANGE &&
          threshold->constraint.range->min == 0 && threshold->constraint.range->max == 255 &&
          !SANE_OPTION_IS_ACTIVE(threshold->cap), "threshold descriptor, inactive in Color");
    char name[32] = {};
    check(d.control(OPT_MODE, SANE_ACTION_GET_VALUE, name, nullptr) == SANE_STATUS_GOOD &&
          !std::strcmp(name, SANE_VALUE_SCAN_MODE_COLOR), "default mode");
    SANE_Word word = 100;
    check(d.control(OPT_THRESHOLD, SANE_ACTION_SET_VALUE, &word, nullptr) == SANE_STATUS_INVAL,
          "inactive threshold refused");
    check(set_mode(d, "Halftone", SANE_STATUS_INVAL, "unknown mode refused") == 0 &&
          set_mode(d, "Black & White", SANE_STATUS_INVAL,
                   "legacy mode is not advertised") == 0 &&
          d.control(OPT_MODE, SANE_ACTION_GET_VALUE, name, nullptr) == SANE_STATUS_GOOD &&
          !std::strcmp(name, SANE_VALUE_SCAN_MODE_COLOR), "mode unchanged after refusal");

    const double mm = 25.4 / 300.0;
    set_area(d, 3 * mm, 4 * mm, 13 * mm, 29 * mm);           // 10 x 25 pixels
    SANE_Int info = set_mode(d, SANE_VALUE_SCAN_MODE_GRAY, SANE_STATUS_GOOD, "gray accepted");
    check(info == (SANE_INFO_RELOAD_PARAMS | SANE_INFO_RELOAD_OPTIONS), "gray reload flags");
    check(set_mode(d, SANE_VALUE_SCAN_MODE_GRAY, SANE_STATUS_GOOD, "gray again") == 0,
          "same mode: nothing to reload");
    SANE_Parameters p{};
    d.parameters(&p);
    check(p.format == SANE_FRAME_GRAY && p.depth == 8 && p.pixels_per_line == 10 &&
          p.bytes_per_line == 10 && p.lines == 25 && p.last_frame, "gray parameters");
    check(d.start() == SANE_STATUS_GOOD, "gray start");
    SANE_Status end = SANE_STATUS_GOOD;
    check(read_all(d, 3, &end) == mode_model(3, 4, 10, 25, false, 0) && end == SANE_STATUS_EOF,
          "gray frame content");
    d.cancel();

    info = set_mode(d, SANE_VALUE_SCAN_MODE_LINEART, SANE_STATUS_GOOD, "Lineart accepted");
    check(d.control(OPT_MODE, SANE_ACTION_GET_VALUE, name, nullptr) == SANE_STATUS_GOOD &&
          !std::strcmp(name, SANE_VALUE_SCAN_MODE_LINEART), "canonical Lineart readback");
    check(info == (SANE_INFO_RELOAD_PARAMS | SANE_INFO_RELOAD_OPTIONS) &&
          SANE_OPTION_IS_ACTIVE(d.descriptor(OPT_THRESHOLD)->cap), "threshold active");
    word = 0;
    check(d.control(OPT_THRESHOLD, SANE_ACTION_GET_VALUE, &word, nullptr) == SANE_STATUS_GOOD &&
          word == 129, "default threshold");
    word = 300;
    check(d.control(OPT_THRESHOLD, SANE_ACTION_SET_VALUE, &word, &info) == SANE_STATUS_GOOD &&
          word == 255 && info == SANE_INFO_INEXACT, "threshold clamped high");
    word = -5;
    check(d.control(OPT_THRESHOLD, SANE_ACTION_SET_VALUE, &word, &info) == SANE_STATUS_GOOD &&
          word == 0 && info == SANE_INFO_INEXACT, "threshold clamped low");
    for (const unsigned value : {0u, 1u, 77u, 129u, 255u}) {
        word = static_cast<SANE_Word>(value);
        check(d.control(OPT_THRESHOLD, SANE_ACTION_SET_VALUE, &word, &info) == SANE_STATUS_GOOD &&
              info == 0, "threshold set exactly, parameters unchanged");
        for (const double width : {10.0, 8.0, 1.0, 40.0}) {
            set_area(d, 0, 2 * mm, width * mm, 7 * mm);
            d.parameters(&p);
            const auto w = static_cast<std::uint32_t>(width);
            check(p.format == SANE_FRAME_GRAY && p.depth == 1 && p.pixels_per_line ==
                  static_cast<SANE_Int>(w) && p.bytes_per_line ==
                  static_cast<SANE_Int>((w + 7) / 8) && p.lines == 5, "black & white parameters");
            check(d.start() == SANE_STATUS_GOOD, "black & white start");
            const auto frame = read_all(d, 1, &end);
            d.cancel();
            if (frame != mode_model(0, 2, w, 5, true, value) || end != SANE_STATUS_EOF) {
                check(false, "black & white frame content");
                return;
            }
        }
    }
    // Mode fixed at start: refused while the frame is active.
    check(d.start() == SANE_STATUS_GOOD, "start for busy check");
    SANE_Byte byte;
    SANE_Int got;
    check(d.read(&byte, 1, &got) == SANE_STATUS_GOOD, "first black & white byte");
    set_mode(d, SANE_VALUE_SCAN_MODE_COLOR, SANE_STATUS_DEVICE_BUSY, "mode change refused");
    d.parameters(&p);
    check(p.depth == 1, "started parameters kept");
    d.cancel();
    set_mode(d, SANE_VALUE_SCAN_MODE_COLOR, SANE_STATUS_GOOD, "back to color");
    d.parameters(&p);
    check(p.format == SANE_FRAME_RGB && p.depth == 8 && !SANE_OPTION_IS_ACTIVE(
          d.descriptor(OPT_THRESHOLD)->cap), "color parameters and inactive threshold");
    while (d.acquiring()) std::this_thread::yield();
    check(state.acquisitions == state.releases, "one acquisition per frame in every mode");
    // Gray once, Lineart 5 x 4 + 1 times: always the gray acquisition.
    bool gray_only = state.modes.size() == 22 && state.modes[0] == ImageMode::GRAY;
    for (std::size_t i = 1; gray_only && i < state.modes.size(); ++i)
        gray_only = state.modes[i] == ImageMode::BLACK_WHITE;
    check(gray_only, "acquired mode passed to the acquirer");
}

void test_adaptive_options()
{
    FakeState state;
    Device d(std::unique_ptr<Acquirer>(new FakeAcquirer(state)), g_channel);
    const auto index = OPT_ADAPTIVE_THRESHOLD;
    const auto* desc = d.descriptor(index);
    check(desc && !std::strcmp(desc->name, "adaptive-threshold") &&
          desc->type == SANE_TYPE_BOOL && desc->unit == SANE_UNIT_NONE &&
          desc->size == sizeof(SANE_Word) && (desc->cap & SANE_CAP_SOFT_DETECT) &&
          SANE_OPTION_IS_SETTABLE(desc->cap) && !(desc->cap & SANE_CAP_AUTOMATIC) &&
          !SANE_OPTION_IS_ACTIVE(desc->cap), "adaptive descriptor");
    SANE_Word value = SANE_TRUE;
    SANE_Int info = -1;
    check(d.control(index, SANE_ACTION_GET_VALUE, &value, &info) == SANE_STATUS_GOOD &&
          value == SANE_FALSE && info == 0, "adaptive default false");
    value = SANE_TRUE;
    check(d.control(index, SANE_ACTION_SET_VALUE, &value, nullptr) == SANE_STATUS_INVAL,
          "adaptive inactive outside B&W");
    set_mode(d, "Lineart", SANE_STATUS_GOOD, "B&W");
    check(SANE_OPTION_IS_ACTIVE(desc->cap), "adaptive active in B&W");
    value = 77;
    check(d.control(OPT_THRESHOLD, SANE_ACTION_SET_VALUE, &value, nullptr) == SANE_STATUS_GOOD,
          "remember manual threshold");
    value = 2;
    check(d.control(index, SANE_ACTION_SET_VALUE, &value, nullptr) == SANE_STATUS_INVAL &&
          d.control(index, SANE_ACTION_SET_AUTO, &value, nullptr) == SANE_STATUS_INVAL,
          "invalid Boolean and SET_AUTO");
    value = SANE_TRUE;
    check(d.control(index, SANE_ACTION_SET_VALUE, &value, &info) == SANE_STATUS_GOOD &&
          info == SANE_INFO_RELOAD_OPTIONS &&
          !SANE_OPTION_IS_ACTIVE(d.descriptor(OPT_THRESHOLD)->cap), "adaptive reload");
    check(d.control(index, SANE_ACTION_SET_VALUE, &value, &info) == SANE_STATUS_GOOD &&
          info == 0, "unchanged adaptive option");
    set_mode(d, "Gray", SANE_STATUS_GOOD, "gray mode");
    check(!SANE_OPTION_IS_ACTIVE(desc->cap) &&
          !SANE_OPTION_IS_ACTIVE(d.descriptor(OPT_THRESHOLD)->cap), "both inactive in gray");
    set_mode(d, "Lineart", SANE_STATUS_GOOD, "B&W again");
    check(d.control(index, SANE_ACTION_GET_VALUE, &value, nullptr) == SANE_STATUS_GOOD &&
          value == SANE_TRUE && !SANE_OPTION_IS_ACTIVE(d.descriptor(OPT_THRESHOLD)->cap),
          "adaptive choice retained");
    // A single-pixel crop at any dpi reduces to the inclusive dark floor.
    const double mm = 25.4/300;
    set_area(d, 0, 0, mm, mm);
    SANE_Parameters p{};
    d.parameters(&p);
    check(p.depth == 1 && p.lines == 1 && p.bytes_per_line == 1, "adaptive parameters");
    check(d.start() == SANE_STATUS_GOOD, "adaptive start");
    value = SANE_FALSE;
    check(d.control(index, SANE_ACTION_SET_VALUE, &value, &info) == SANE_STATUS_DEVICE_BUSY,
          "adaptive setting refused during active frame");
    SANE_Status end;
    check(read_all(d, 1, &end) == std::vector<std::uint8_t>{0x80} && end == SANE_STATUS_EOF,
          "adaptive singleton and padding");
    check(d.control(index, SANE_ACTION_SET_VALUE, &value, &info) == SANE_STATUS_GOOD &&
          info == SANE_INFO_RELOAD_OPTIONS &&
          SANE_OPTION_IS_ACTIVE(d.descriptor(OPT_THRESHOLD)->cap), "manual enabled again");
    check(d.control(OPT_THRESHOLD, SANE_ACTION_GET_VALUE, &value, nullptr) == SANE_STATUS_GOOD &&
          value == 77, "manual threshold retained");
    SANE_Word zero = 0;
    check(d.control(OPT_THRESHOLD, SANE_ACTION_SET_VALUE, &zero, nullptr) == SANE_STATUS_GOOD &&
          d.start() == SANE_STATUS_GOOD &&
          read_all(d, 1, &end) == std::vector<std::uint8_t>{0} && end == SANE_STATUS_EOF,
          "manual frame following adaptive, immediate restart");

    // A held next scan has not published any binary rows. Cancel it, then
    // cancel a pending restart before the preceding worker can release.
    {
        std::lock_guard<std::mutex> lock(state.mutex);
        state.hold = true;
    }
    value = SANE_TRUE;
    check(d.control(index, SANE_ACTION_SET_VALUE, &value, nullptr) == SANE_STATUS_GOOD &&
          d.start() == SANE_STATUS_GOOD, "hold adaptive before publication");
    {
        std::unique_lock<std::mutex> lock(state.mutex);
        state.cv.wait(lock, [&] { return state.inside; });
    }
    SANE_Byte byte = 0;
    SANE_Int got = -1;
    check(d.set_io_mode(SANE_TRUE) == SANE_STATUS_GOOD &&
          d.read(&byte, 1, &got) == SANE_STATUS_GOOD && got == 0, "no premature adaptive row");
    d.cancel();
    check(d.read(&byte, 1, &got) == SANE_STATUS_CANCELLED && got == 0,
          "adaptive cancelled before first row");
    std::atomic<bool> returned{false};
    SANE_Status next = SANE_STATUS_INVAL;
    std::thread pending([&] { next = d.start(); returned.store(true); });
    const auto deadline = std::chrono::steady_clock::now()+std::chrono::seconds(2);
    while (d.control(index, SANE_ACTION_SET_VALUE, &value, nullptr) != SANE_STATUS_DEVICE_BUSY &&
           std::chrono::steady_clock::now() < deadline) std::this_thread::yield();
    check(!returned.load() && g_channel.requested(), "adaptive restart waits with old cancel set");
    d.cancel();
    const auto cancel_deadline = std::chrono::steady_clock::now()+std::chrono::seconds(2);
    while (!returned.load() && std::chrono::steady_clock::now() < cancel_deadline)
        std::this_thread::yield();
    check(returned.load(), "adaptive pending restart interrupted");
    {
        std::lock_guard<std::mutex> lock(state.mutex);
        state.hold = false;
        state.cv.notify_all();
    }
    pending.join();
    check(next == SANE_STATUS_CANCELLED, "pending restart result");
    SANE_Word dpi = 600;
    check(d.control(OPT_RESOLUTION, SANE_ACTION_SET_VALUE, &dpi, nullptr) == SANE_STATUS_GOOD,
          "adaptive change resolution after cancel");
    set_area(d, 0, 0, mm/2, mm/2);
    check(d.start() == SANE_STATUS_GOOD &&
          read_all(d, 1, &end) == std::vector<std::uint8_t>{0x80} && end == SANE_STATUS_EOF,
          "adaptive fresh 600 dpi state");
}
// Resolutions: word list {100, 200, 300, 600}, nearest-value rounding (a tie
// to the higher), the acquirer's geometry at each one, and the host
// reduction compared with an independent model of the observed Windows rule.
std::uint8_t windows_model(const std::vector<std::uint8_t>& src, std::size_t width, unsigned bpp,
                           std::uint32_t dpi, std::size_t ox, std::size_t oy, unsigned c)
{
    // Windows: per axis, vertical first, floor after each pass. 200 dpi:
    // (2a + b) / 3 and (b + 2c) / 3; 100 dpi: (a + b + c) / 3.
    const auto pass = [dpi](unsigned a, unsigned b, unsigned d, std::size_t phase) {
        if (dpi == 100) return (a + b + d) / 3;
        return phase == 0 ? (2 * a + b) / 3 : (b + 2 * d) / 3;
    };
    const std::size_t n = dpi / 100, gx = ox / n * 3, gy = oy / n * 3;
    unsigned column[3];
    for (unsigned i = 0; i < 3; ++i) {
        const auto at = [&](std::size_t y) { return src[(y * width + gx + i) * bpp + c]; };
        column[i] = pass(at(gy), at(gy + 1), at(gy + 2), oy % n);
    }
    return static_cast<std::uint8_t>(pass(column[0], column[1], column[2], ox % n));
}

void test_resolution()
{
    check(full_platen_geometry(100).width_px == 850 &&
          full_platen_geometry(100).height_px == 1170 &&
          full_platen_geometry(200).width_px == 1700 &&
          full_platen_geometry(200).height_px == 2340,
          "full-platen 100/200-dpi geometry");
    bool threw = false;
    try { full_platen_geometry(1201); } catch (const std::invalid_argument&) { threw = true; }
    check(threw, "out of range geometry rejected");
    const auto reduce = [](std::vector<std::uint8_t> src, unsigned w, unsigned h,
                           unsigned bpp, unsigned x, unsigned y, unsigned r,
                           unsigned ow, unsigned oh) {
        reduce_area_in_place(src, w, h, bpp, x, y, r, ow, oh);
        return src;
    };
    for (const unsigned bpp : {1u, 3u})
        for (const std::uint32_t dpi : {100u, 200u}) {
            const std::size_t w = 11, h = 8;                 // incomplete trailing groups
            const auto src = bpp == 3 ? image_of({11, 8, 300}) : gray_image_of({11, 8, 300});
            const std::size_t n = dpi / 100, ow = w / 3 * n, oh = h / 3 * n;
            const auto out = reduce(src, w, h, bpp, 300, 300, dpi, ow, oh);
            bool same = out.size() == ow * oh * bpp;
            for (std::size_t y = 0; same && y < oh; ++y)
                for (std::size_t x = 0; same && x < ow; ++x)
                    for (unsigned c = 0; same && c < bpp; ++c)
                        same = out[(y * ow + x) * bpp + c] ==
                               windows_model(src, w, bpp, dpi, x, y, c);
            check(same, "300-dpi reduction equals the Windows model");
        }
    // Hand-computed: rows (10,11,12) (0,0,0) (255,1,0); 200 dpi, column 0:
    // vertical (2*10+0)/3=6, (0+2*255)/3=170; column 1: 7, 0; column 2: 8, 0;
    // horizontal on (6,7,8): (12+7)/3=6, (7+16)/3=7; on (170,0,0): 113, 0.
    // 100 dpi: vertical 265/3=88, 12/3=4, 12/3=4; horizontal 96/3=32.
    const std::vector<std::uint8_t> grid{10, 11, 12, 0, 0, 0, 255, 1, 0};
    check(reduce(grid, 3, 3, 1, 300, 300, 200, 2, 2) == std::vector<std::uint8_t>({6, 7, 113, 0}),
          "200-dpi floors after each pass");
    check(reduce(grid, 3, 3, 1, 300, 300, 100, 1, 1) == std::vector<std::uint8_t>({32}),
          "100-dpi floors after each pass");
    threw = false;
    try { reduce(grid, 3, 3, 1, 300, 300, 301, 3, 3); }
    catch (const std::invalid_argument&) { threw = true; }
    check(threw, "unsupported resampling refused");
    // Row pairs (FULL_PLATEN_150): floor mean.
    const std::vector<std::uint8_t> rows{10, 255, 11, 0, 7, 9};   // 3 rows x 2 bytes
    check(reduce(rows, 2, 3, 1, 150, 300, 150, 2, 1) == std::vector<std::uint8_t>{10, 127},
          "row-pair floor mean");
    check(reduce({1, 2, 3, 4, 5, 6}, 3, 2, 1, 150, 150, 150, 2, 2) == std::vector<std::uint8_t>{1, 2, 4, 5},
          "column trim");

    FakeState state;
    Device d(std::unique_ptr<Acquirer>(new FakeAcquirer(state)), g_channel);
    const auto* res = d.descriptor(OPT_RESOLUTION);
    check(res->constraint_type == SANE_CONSTRAINT_RANGE &&
          res->constraint.range->min == 100 && res->constraint.range->max == 1200 &&
          res->constraint.range->quant == 1, "integer resolution range");
    SANE_Word current = 0;
    d.control(OPT_RESOLUTION, SANE_ACTION_GET_VALUE, &current, nullptr);
    check(current == 300, "300 dpi by default");
    const struct { SANE_Word in, out; SANE_Int info; } cases[] = {
        {100, 100, SANE_INFO_RELOAD_PARAMS}, {200, 200, SANE_INFO_RELOAD_PARAMS},
        {300, 300, SANE_INFO_RELOAD_PARAMS}, {600, 600, SANE_INFO_RELOAD_PARAMS},
        {50, 100, SANE_INFO_RELOAD_PARAMS | SANE_INFO_INEXACT},
        {149, 149, SANE_INFO_RELOAD_PARAMS},
        {150, 150, SANE_INFO_RELOAD_PARAMS},
        {449, 449, SANE_INFO_RELOAD_PARAMS},
        {450, 450, SANE_INFO_RELOAD_PARAMS},
        {899, 899, SANE_INFO_RELOAD_PARAMS},
        {900, 900, SANE_INFO_RELOAD_PARAMS},
        {1200, 1200, SANE_INFO_RELOAD_PARAMS},
        {4800, 1200, SANE_INFO_RELOAD_PARAMS | SANE_INFO_INEXACT}};
    for (const auto& c : cases) {
        SANE_Word word = c.in;
        SANE_Int info = 0;
        check(d.control(OPT_RESOLUTION, SANE_ACTION_SET_VALUE, &word, &info) == SANE_STATUS_GOOD &&
              word == c.out && info == c.info, "resolution rounding");
    }
    for (const std::uint32_t dpi : {100u, 200u, 600u, 1200u}) {
        SANE_Word word = static_cast<SANE_Word>(dpi);
        d.control(OPT_RESOLUTION, SANE_ACTION_SET_VALUE, &word, nullptr);
        const double mm = 25.4 / dpi;
        set_area(d, 2 * mm, 3 * mm, 6 * mm, 8 * mm);           // 4 x 5 pixels
        SANE_Parameters p{};
        d.parameters(&p);
        check(p.pixels_per_line == 4 && p.lines == 5 && p.bytes_per_line == 12,
              "parameters at the selected resolution");
        check(d.start() == SANE_STATUS_GOOD, "start at the selected resolution");
        SANE_Status end = SANE_STATUS_GOOD;
        const auto frame = read_all(d, 7, &end);
        bool ok = end == SANE_STATUS_EOF && frame.size() == 60;
        for (std::uint32_t y = 0; ok && y < 5; ++y)
            for (std::uint32_t x = 0; ok && x < 4; ++x)
                for (unsigned c = 0; ok && c < 3; ++c)
                    ok = frame[(y * 4 + x) * 3 + c] == pixel(y + 3, x + 2, c);
        check(ok, "crop of the frame at the selected resolution");
        d.cancel();
        set_area(d, 0, 0, 300, 300);                          // clamped to the surface
        d.parameters(&p);
        const auto platen = fake_geometry(dpi);
        check(p.pixels_per_line == static_cast<SANE_Int>(platen.width_px) &&
              p.lines == static_cast<SANE_Int>(platen.height_px),
              "full surface at the selected resolution");
    }
    check(state.dpis == std::vector<std::uint32_t>({100, 200, 600, 1200}),
          "resolution passed to the acquirer");
}
} // namespace

// Synthetic cases of the button policy (Software policy, ButtonMonitor):
// the codes are the observed Windows ones (USB) and the INI Delete code.
void test_button_monitor()
{
    using Kind = ButtonRead::Kind;
    PanelButton decoded = PanelButton::DELETE;
    check(decode_button(0x20, decoded) && decoded == PanelButton::COLOR &&
          decode_button(0x08, decoded) && decoded == PanelButton::GRAY &&
          decode_button(0x04, decoded) && decoded == PanelButton::BLACK_WHITE &&
          decode_button(0x40, decoded) && decoded == PanelButton::DELETE,
          "button codes 0x20/0x08/0x04/0x40");
    check(!decode_button(0x00, decoded) && !decode_button(0x24, decoded) &&
          !decode_button(0x01, decoded) && !decode_button(0xff, decoded),
          "unknown and combined codes refused");

    ScriptedButtons source;
    ButtonMonitor monitor(source, &record_log);
    std::uint64_t t = 1000;
    // First poll of a handle: drain, the pending press is discarded.
    source.event(0x20);
    check(!monitor.take(PanelButton::COLOR, t, false) && source.reads == 2 &&
          logged("discarded"), "first poll drains a press made before listening");
    // Listening: one read per refresh period, each press presented once.
    t += kButtonMinRefreshMs;
    source.event(0x08);
    check(monitor.take(PanelButton::GRAY, t, false) && source.reads == 3, "gray press presented");
    check(!monitor.take(PanelButton::GRAY, t + 1, false) && source.reads == 3,
          "a press is presented once, no read within the refresh period");
    t += kButtonMinRefreshMs;
    source.event(0x04);
    check(!monitor.take(PanelButton::COLOR, t, false) &&
          monitor.take(PanelButton::BLACK_WHITE, t + 5, false) && source.reads == 4,
          "a press read for another option is latched for its own");
    for (const auto code : {0x20, 0x08, 0x04, 0x40}) {
        t += kButtonMinRefreshMs;
        source.event(static_cast<std::uint8_t>(code));
        PanelButton button = PanelButton::COLOR;
        decode_button(static_cast<std::uint8_t>(code), button);
        check(monitor.take(button, t, false), "each button recognized while listening");
    }
    button_log.clear();
    t += kButtonMinRefreshMs;
    source.event(0x24);
    bool any = false;
    for (std::size_t i = 0; i < kPanelButtonCount; ++i)
        any = any || monitor.take(static_cast<PanelButton>(i), t, false);
    check(!any && logged("not recognized"), "combined code ignored and logged");

    // During this handle's acquisition: no read; afterwards, a drain.
    const unsigned before = source.reads;
    source.event(0x20);
    check(!monitor.take(PanelButton::COLOR, t + 1000, true) &&
          !monitor.take(PanelButton::COLOR, t + 5000, true) && source.reads == before,
          "no endpoint read during an acquisition");
    t += 6000;
    check(!monitor.take(PanelButton::COLOR, t, false) && source.reads == before + 2,
          "press made during the scan discarded by the next poll");

    // A start consumes every latched press.
    t += kButtonMinRefreshMs;
    source.event(0x08);
    check(!monitor.take(PanelButton::COLOR, t, false), "gray latched");
    monitor.acquisition_started();
    t += kButtonMinRefreshMs;
    check(!monitor.take(PanelButton::GRAY, t, false), "start cleared the latched press");

    // BUSY (another process holds the interface), reported once per episode;
    // the next successful poll is a drain.
    button_log.clear();
    for (int i = 0; i < 3; ++i) {
        t += kButtonMinRefreshMs;
        source.push(Kind::BUSY);
        check(!monitor.take(PanelButton::COLOR, t, false), "busy: no press");
    }
    check(button_log.size() == 1, "busy reported once per episode");
    t += kButtonMinRefreshMs;
    source.event(0x20);
    check(!monitor.take(PanelButton::COLOR, t, false) && logged("discarded"),
          "press retained during another process's scan discarded");
    t += kButtonMinRefreshMs;
    source.push(Kind::ERROR);
    check(!monitor.take(PanelButton::COLOR, t, false) && logged("read failed"), "error logged");
    t += kButtonMinRefreshMs;
    source.event(0x40);
    check(!monitor.take(PanelButton::DELETE, t, false), "drain after an error");
    // A gap longer than the continuity bound: drain.
    t += kButtonContinuityGapMs + 1;
    source.event(0x40);
    check(!monitor.take(PanelButton::DELETE, t, false), "drain after a long gap");
    // A drain stops after kButtonMaxDrainReads reads; still draining next time.
    t += kButtonMinRefreshMs;
    check(monitor.take(PanelButton::DELETE, t + 0, false) == false, "listening after the drain");
    t += kButtonMinRefreshMs;
    source.push(Kind::ERROR);
    check(!monitor.take(PanelButton::COLOR, t, false), "error: continuity lost");
    t += kButtonMinRefreshMs;
    const unsigned start = source.reads;
    for (unsigned i = 0; i < kButtonMaxDrainReads + 1; ++i) source.event(0x20);
    check(!monitor.take(PanelButton::COLOR, t, false) &&
          source.reads == start + kButtonMaxDrainReads, "drain bounded");
    t += kButtonMinRefreshMs;
    check(!monitor.take(PanelButton::COLOR, t, false) && source.reads == start +
          kButtonMaxDrainReads + 2, "drain continues at the next poll");
    t += kButtonMinRefreshMs;
    source.event(0x20);
    check(monitor.take(PanelButton::COLOR, t, false), "listening again after the drain");
    check(!source.bad_timeout, "every read bounded by kButtonReadTimeoutMs");

    // Even without a failed or late poll, a changed bus/address discards a
    // wake report. After the empty drain the next genuine press is delivered.
    {
        ScriptedButtons reconnect;
        ButtonMonitor attachment(reconnect, &record_log);
        reconnect.push(Kind::NONE, 0, 1);
        check(!attachment.take(PanelButton::COLOR, 1000, false), "initial attachment");
        reconnect.push(Kind::EVENT, 0x40, 2);
        reconnect.push(Kind::NONE, 0, 2);
        check(!attachment.take(PanelButton::DELETE, 1200, false), "wake event discarded");
        reconnect.push(Kind::EVENT, 0x20, 2);
        check(attachment.take(PanelButton::COLOR, 1400, false), "first genuine event after wake");
        reconnect.push(Kind::NONE, 0, 3);
        check(!attachment.take(PanelButton::COLOR, 1600, false), "changed attachment without residual event");
        reconnect.push(Kind::EVENT, 0x08, 3);
        check(attachment.take(PanelButton::GRAY, 1800, false), "no unnecessary extra drain");
    }

    // Every loss of continuity discards a press already latched (and not
    // yet queried): it can never start a scan later.
    const auto latch_gray = [&]() {
        t += kButtonMinRefreshMs;
        source.event(0x08);
        check(!monitor.take(PanelButton::COLOR, t, false) && monitor.latched(), "gray latched");
    };
    const auto relisten = [&]() {
        t += kButtonMinRefreshMs;
        monitor.take(PanelButton::COLOR, t, false);          // drain
        check(!monitor.latched(), "nothing latched after the drain");
    };
    latch_gray();
    t += kButtonMinRefreshMs;
    source.push(Kind::BUSY);
    check(!monitor.take(PanelButton::COLOR, t, false) && !monitor.latched() &&
          !monitor.take(PanelButton::GRAY, t, false), "BUSY discards a latched press");
    relisten();
    latch_gray();
    t += kButtonMinRefreshMs;
    source.push(Kind::ERROR);
    check(!monitor.take(PanelButton::BLACK_WHITE, t, false) &&
          !monitor.take(PanelButton::GRAY, t, false), "ERROR discards a latched press");
    relisten();
    latch_gray();
    check(!monitor.take(PanelButton::COLOR, t + 10, true) &&
          !monitor.take(PanelButton::GRAY, t + 20, false), "acquisition discards a latched press");
    relisten();
    latch_gray();
    t += kButtonContinuityGapMs + 1;
    check(!monitor.take(PanelButton::GRAY, t, false), "a long gap discards a latched press");
    relisten();
    latch_gray();
    const std::uint64_t pressed = t;
    t += kButtonMinRefreshMs;
    check(!monitor.take(PanelButton::COLOR, t, false) && monitor.latched(), "still latched");
    t = pressed + kButtonLatchLifetimeMs + 1;
    check(!monitor.take(PanelButton::GRAY, t, false) && !monitor.latched(),
          "a latched press expires");
    // A failure is logged once per episode, not at every poll.
    button_log.clear();
    for (int i = 0; i < 5; ++i) {
        t += kButtonMinRefreshMs;
        source.push(Kind::ERROR);
        monitor.take(PanelButton::COLOR, t, false);
    }
    check(button_log.size() == 1 && logged("read failed"), "error logged once per episode");
    t += kButtonMinRefreshMs;
    monitor.take(PanelButton::COLOR, t, false);
    check(logged("readable again") && button_log.size() == 2, "recovery logged once");
    relisten();
    latch_gray();
    monitor.acquisition_started();
    check(!monitor.latched(), "a start consumes the latched press");
    t += kButtonMinRefreshMs;
    check(!monitor.take(PanelButton::GRAY, t, false), "and nothing is presented after it");
}

void wait_refresh()
{
    std::this_thread::sleep_for(std::chrono::milliseconds(kButtonMinRefreshMs + 20));
}

SANE_Word button_value(Device& d, SANE_Int option)
{
    SANE_Word value = -1;
    if (d.control(option, SANE_ACTION_GET_VALUE, &value, nullptr) != SANE_STATUS_GOOD) return -1;
    return value;
}

void test_device_buttons()
{
    const char* names[] = {"button-color", "button-gray", "button-bw", "button-delete"};
    {
        // Disabled: inactive sensors, false, no endpoint at all.
        FakeState state;
        Device d(std::unique_ptr<Acquirer>(new FakeAcquirer(state)), g_channel);
        check(std::strcmp(d.descriptor(OPT_SENSOR_GROUP)->title, "Sensors") == 0 &&
              d.descriptor(OPT_SENSOR_GROUP)->type == SANE_TYPE_GROUP, "sensor group");
        for (SANE_Int o = OPT_BUTTON_COLOR; o <= OPT_BUTTON_DELETE; ++o) {
            const auto* desc = d.descriptor(o);
            check(std::strcmp(desc->name, names[o - OPT_BUTTON_COLOR]) == 0 &&
                  desc->type == SANE_TYPE_BOOL && !SANE_OPTION_IS_ACTIVE(desc->cap) &&
                  button_value(d, o) == SANE_FALSE, "disabled sensor");
        }
    }
    FakeState state;
    ScriptedButtons source;
    Device d(std::unique_ptr<Acquirer>(new FakeAcquirer(state, &source)), g_channel);
    for (SANE_Int o = OPT_BUTTON_COLOR; o <= OPT_BUTTON_DELETE; ++o) {
        const auto* desc = d.descriptor(o);
        check(SANE_OPTION_IS_ACTIVE(desc->cap) && !SANE_OPTION_IS_SETTABLE(desc->cap) &&
              (desc->cap & SANE_CAP_HARD_SELECT) && (desc->cap & SANE_CAP_SOFT_DETECT) &&
              (desc->cap & SANE_CAP_ADVANCED), "active read-only sensor caps");
        SANE_Word value = SANE_TRUE;
        check(d.control(o, SANE_ACTION_SET_VALUE, &value, nullptr) == SANE_STATUS_INVAL,
              "a sensor cannot be set");
    }
    check(source.count() == 0, "no endpoint read before a frontend polls");
    source.event(0x08);
    check(button_value(d, OPT_BUTTON_GRAY) == SANE_FALSE, "first poll drains");
    wait_refresh();
    source.event(0x08);
    check(button_value(d, OPT_BUTTON_GRAY) == SANE_TRUE &&
          button_value(d, OPT_BUTTON_GRAY) == SANE_FALSE, "press presented once");
    // The mode option is unchanged by a press: the frontend selects it.
    char mode[32] = {0};
    d.control(OPT_MODE, SANE_ACTION_GET_VALUE, mode, nullptr);
    check(std::strcmp(mode, "Color") == 0, "a press changes no option");
    // A press latched before sane_start() is consumed by it.
    wait_refresh();
    source.event(0x20);
    check(button_value(d, OPT_BUTTON_DELETE) == SANE_FALSE, "color latched");
    {
        std::lock_guard<std::mutex> lock(state.mutex);
        state.hold = true;
    }
    check(d.start() == SANE_STATUS_GOOD, "start with a latched press");
    {
        std::unique_lock<std::mutex> lock(state.mutex);
        state.cv.wait(lock, [&state]() { return state.inside; });
    }
    const unsigned reads = source.count();
    source.event(0x04);
    wait_refresh();
    check(button_value(d, OPT_BUTTON_COLOR) == SANE_FALSE &&
          button_value(d, OPT_BUTTON_BW) == SANE_FALSE && source.count() == reads,
          "no read and no press during the acquisition");
    {
        std::lock_guard<std::mutex> lock(state.mutex);
        state.hold = false;
    }
    state.cv.notify_all();
    read_all(d, 4096);
    d.cancel();
    wait_refresh();
    check(button_value(d, OPT_BUTTON_BW) == SANE_FALSE && source.count() == reads + 2,
          "press made during the scan discarded after it");
    wait_refresh();
    source.event(0x04);
    check(button_value(d, OPT_BUTTON_BW) == SANE_TRUE, "listening again after the scan");
    check(!source.bad_timeout, "device reads are bounded");
}

int main()
{
    g_channel.open();
    test_geometry();
    test_device_contract();
    test_concurrency_and_cancel();
    test_publication_before_return();
    test_cancelled_frame_lifetime();
    test_modes();
    test_adaptive_options();
    test_resolution();
    test_button_monitor();
    test_device_buttons();
    if (failures) {
        std::fprintf(stderr, "%d failure(s)\n", failures);
        return 1;
    }
    std::puts("OPTICBOOK4800_SANE_API_OK");
    return 0;
}
