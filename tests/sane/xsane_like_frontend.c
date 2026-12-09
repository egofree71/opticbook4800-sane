// SPDX-License-Identifier: GPL-2.0-or-later

/*
 * XSane-like SANE frontend for offline integration tests.
 *
 * Linked against the system libsane (the `dll` meta-backend), it loads the
 * SIMULATION build of libsane-opticbook4800.so.1 and replays the calls a
 * graphical frontend such as XSane makes: option enumeration and checks,
 * preview over the whole surface with non-blocking reads driven by
 * select(), sane_cancel() after EOF, rectangle changes with
 * SANE_INFO_RELOAD_PARAMS, scans of other areas with odd read sizes,
 * invalid rectangles, cancellation, close and reopen. Every delivered byte
 * is compared with an independent oracle of the synthetic image:
 *
 *   raw(offset) = (offset * 7 + (offset >> 11)) & 0xff     (synthetic GL845)
 *   Color: aligned(row, x, c) = raw((row + shift[c]) * 7650 + 3x + c),
 *          shift = 0/6/12
 *   Gray: raw(row * 2550 + x), the hardware gray acquisition;
 *   Lineart: bit 1 (black) when that gray byte is < threshold,
 *   leftmost pixel in the MSB, lines padded with 0 (SANE 1.0, section 3.2)
 *
 * This is NOT XSane itself and NOT the physical scanner.
 * Usage: xsane_like_frontend normal|fault|resolutions|power-cycle
 */
#include <sane/sane.h>
#include <sane/saneopts.h>

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <unistd.h>

#define W 2550u
#define H 3510u
#define RAW_LINE (W * 3u)

static int failures = 0;

#define CHECK(cond, ...)                                                  \
    do {                                                                  \
        if (!(cond)) {                                                    \
            fprintf(stderr, "CHECK FAILED %s:%d: ", __FILE__, __LINE__);  \
            fprintf(stderr, __VA_ARGS__);                                 \
            fprintf(stderr, "\n");                                        \
            ++failures;                                                   \
        }                                                                 \
    } while (0)

static unsigned char oracle(unsigned row, unsigned x, unsigned c)
{
    static const unsigned shift[3] = {0, 6, 12};
    const uint32_t offset = (row + shift[c]) * RAW_LINE + x * 3u + c;
    return (unsigned char)((offset * 7u + (offset >> 11)) & 0xffu);
}

static unsigned char gray_oracle(unsigned row, unsigned x)
{
    const uint32_t offset = row * W + x;
    return (unsigned char)((offset * 7u + (offset >> 11)) & 0xffu);
}

#define BLACK_WHITE "Lineart"
enum { MODE_COLOR, MODE_GRAY, MODE_BLACK_WHITE };
static int frame_mode = MODE_COLOR;     /* what the frame being read must be */
static unsigned frame_threshold = 129;

static unsigned bytes_per_line(unsigned w)
{
    return frame_mode == MODE_COLOR ? 3u * w : frame_mode == MODE_GRAY ? w : (w + 7u) / 8u;
}

/* Expected byte `index` of an output line starting at pixel (x0, row). */
static unsigned char expected(unsigned row, unsigned x0, unsigned w, size_t index)
{
    if (frame_mode == MODE_COLOR)
        return oracle(row, x0 + (unsigned)(index / 3), (unsigned)(index % 3));
    if (frame_mode == MODE_GRAY) return gray_oracle(row, x0 + (unsigned)index);
    unsigned bits = 0;
    for (unsigned bit = 0; bit < 8; ++bit) {
        const unsigned x = (unsigned)index * 8u + bit;
        if (x < w && gray_oracle(row, x0 + x) < frame_threshold) bits |= 0x80u >> bit;
    }
    return (unsigned char)bits;
}

static SANE_Handle handle;
static SANE_Int opt_mode = -1, opt_res = -1, opt_preview = -1, opt_threshold = -1;
static SANE_Int opt_tlx = -1, opt_tly = -1, opt_brx = -1, opt_bry = -1;
static SANE_Word max_x, max_y;

static void find_options(void)
{
    SANE_Int count = 0;
    CHECK(sane_control_option(handle, 0, SANE_ACTION_GET_VALUE, &count, NULL) ==
          SANE_STATUS_GOOD, "number of options");
    CHECK(count >= 10, "option count %d", count);
    for (SANE_Int i = 1; i < count; ++i) {
        const SANE_Option_Descriptor* d = sane_get_option_descriptor(handle, i);
        CHECK(d != NULL, "descriptor %d", i);
        if (!d || d->type == SANE_TYPE_GROUP || !d->name) continue;
        if (!strcmp(d->name, SANE_NAME_SCAN_MODE)) {
            opt_mode = i;
            CHECK(d->type == SANE_TYPE_STRING &&
                  d->constraint_type == SANE_CONSTRAINT_STRING_LIST &&
                  !strcmp(d->constraint.string_list[0], SANE_VALUE_SCAN_MODE_COLOR) &&
                  !strcmp(d->constraint.string_list[1], SANE_VALUE_SCAN_MODE_GRAY) &&
                  !strcmp(d->constraint.string_list[2], BLACK_WHITE) &&
                  d->constraint.string_list[3] == NULL, "mode descriptor");
        } else if (!strcmp(d->name, SANE_NAME_THRESHOLD)) {
            opt_threshold = i;
            CHECK(d->type == SANE_TYPE_INT && d->constraint_type == SANE_CONSTRAINT_RANGE &&
                  d->constraint.range->min == 0 && d->constraint.range->max == 255,
                  "threshold descriptor");
        } else if (!strcmp(d->name, SANE_NAME_SCAN_RESOLUTION)) {
            opt_res = i;
            CHECK(d->type == SANE_TYPE_INT && d->unit == SANE_UNIT_DPI &&
                  d->constraint_type == SANE_CONSTRAINT_RANGE &&
                  d->constraint.range->min == 100 && d->constraint.range->max == 1200 &&
                  d->constraint.range->quant == 1,
                  "resolution descriptor");
        } else if (!strcmp(d->name, SANE_NAME_PREVIEW)) {
            opt_preview = i;
            CHECK(d->type == SANE_TYPE_BOOL, "preview descriptor");
        } else {
            SANE_Int* slot = !strcmp(d->name, SANE_NAME_SCAN_TL_X) ? &opt_tlx :
                             !strcmp(d->name, SANE_NAME_SCAN_TL_Y) ? &opt_tly :
                             !strcmp(d->name, SANE_NAME_SCAN_BR_X) ? &opt_brx :
                             !strcmp(d->name, SANE_NAME_SCAN_BR_Y) ? &opt_bry : NULL;
            if (!slot) continue;
            *slot = i;
            CHECK(d->type == SANE_TYPE_FIXED && d->unit == SANE_UNIT_MM &&
                  d->constraint_type == SANE_CONSTRAINT_RANGE &&
                  d->constraint.range->min == 0 && SANE_OPTION_IS_SETTABLE(d->cap) &&
                  SANE_OPTION_IS_ACTIVE(d->cap), "geometry descriptor %s", d->name);
            if (slot == &opt_brx || slot == &opt_tlx) max_x = d->constraint.range->max;
            else max_y = d->constraint.range->max;
        }
    }
    CHECK(opt_mode > 0 && opt_threshold > 0 && opt_res > 0 && opt_preview > 0 && opt_tlx > 0 &&
          opt_tly > 0 &&
          opt_brx > 0 && opt_bry > 0, "standard options missing");
    /* 2550 and 3510 pixels at 300 dpi (the Windows 8.5 x 11.7-inch page). */
    CHECK(max_x == 14149222 && max_y == 19475988, "ranges %d %d", max_x, max_y);
}

static SANE_Int set_word(SANE_Int option, SANE_Word value, SANE_Status expected)
{
    SANE_Int info = -1;
    const SANE_Status status = sane_control_option(handle, option, SANE_ACTION_SET_VALUE,
                                                   &value, &info);
    CHECK(status == expected, "set option %d -> %s", option, sane_strstatus(status));
    return info;
}

static void set_area_mm(double tlx, double tly, double brx, double bry)
{
    /* XSane sets the four values one by one and reloads the parameters. */
    SANE_Int info = set_word(opt_tlx, SANE_FIX(tlx), SANE_STATUS_GOOD);
    info |= set_word(opt_tly, SANE_FIX(tly), SANE_STATUS_GOOD);
    info |= set_word(opt_brx, SANE_FIX(brx), SANE_STATUS_GOOD);
    info |= set_word(opt_bry, SANE_FIX(bry), SANE_STATUS_GOOD);
    (void)info;
}

static unsigned px(double mm) { return (unsigned)(mm * 300.0 / 25.4 + 0.5); }

/* Reads a whole frame and checks it against the oracle crop. */
static void read_and_check(unsigned x0, unsigned y0, unsigned w, unsigned h,
                           int non_blocking, const int* sizes, int nsizes)
{
    SANE_Parameters p;
    CHECK(sane_get_parameters(handle, &p) == SANE_STATUS_GOOD, "parameters after start");
    CHECK(p.format == (frame_mode == MODE_COLOR ? SANE_FRAME_RGB : SANE_FRAME_GRAY) &&
          p.last_frame == SANE_TRUE && p.depth == (frame_mode == MODE_BLACK_WHITE ? 1 : 8) &&
          p.pixels_per_line == (SANE_Int)w && p.lines == (SANE_Int)h &&
          p.bytes_per_line == (SANE_Int)bytes_per_line(w),
          "parameters %d x %d (bpl %d), expected %u x %u", p.pixels_per_line, p.lines,
          p.bytes_per_line, w, h);
    int fd = -1;
    if (non_blocking) {
        CHECK(sane_set_io_mode(handle, SANE_TRUE) == SANE_STATUS_GOOD, "set_io_mode");
        CHECK(sane_get_select_fd(handle, &fd) == SANE_STATUS_GOOD && fd >= 0, "select fd");
    }
    const size_t line_bytes = bytes_per_line(w);
    const size_t total = line_bytes * h;
    size_t done = 0;
    unsigned mismatches = 0;
    int calls = 0, empty_reads = 0;
    static SANE_Byte buffer[65536 + 17];
    for (;;) {
        if (non_blocking) {
            fd_set set;
            FD_ZERO(&set);
            FD_SET(fd, &set);
            struct timeval tv = {5, 0};
            CHECK(select(fd + 1, &set, NULL, NULL, &tv) >= 0, "select");
        }
        const int want = sizes[calls % nsizes];
        SANE_Int got = -1;
        const SANE_Status status = sane_read(handle, buffer, want, &got);
        ++calls;
        if (status == SANE_STATUS_EOF) { CHECK(got == 0, "EOF with data"); break; }
        CHECK(status == SANE_STATUS_GOOD, "read: %s", sane_strstatus(status));
        if (status != SANE_STATUS_GOOD) return;
        CHECK(got >= 0 && got <= want, "read length %d of %d", got, want);
        if (got == 0) {
            /* Only the non-blocking mode may return no data. */
            CHECK(non_blocking, "blocking read returned no data");
            if (!non_blocking || ++empty_reads > 1000000) return;
            continue;
        }
        for (SANE_Int i = 0; i < got; ++i, ++done) {
            const size_t line = done / line_bytes, in_line = done % line_bytes;
            if (done >= total || buffer[i] != expected(y0 + (unsigned)line, x0, w, in_line))
                ++mismatches;
        }
    }
    CHECK(done == total, "delivered %zu bytes, expected %zu", done, total);
    CHECK(mismatches == 0, "%u pixel bytes differ from the oracle", mismatches);
    SANE_Int got = -1;
    CHECK(sane_read(handle, buffer, 100, &got) == SANE_STATUS_EOF && got == 0, "EOF repeats");
    CHECK(sane_get_parameters(handle, &p) == SANE_STATUS_GOOD && p.lines == (SANE_Int)h,
          "parameters stable after EOF");
}

static void scan_area(double tlx, double tly, double brx, double bry, int non_blocking,
                      const int* sizes, int nsizes)
{
    set_area_mm(tlx, tly, brx, bry);
    const unsigned x0 = px(tlx), y0 = px(tly);
    unsigned x1 = px(brx), y1 = px(bry);
    if (x1 > W) x1 = W;
    if (y1 > H) y1 = H;
    SANE_Parameters p;
    CHECK(sane_get_parameters(handle, &p) == SANE_STATUS_GOOD &&
          p.pixels_per_line == (SANE_Int)(x1 - x0) && p.lines == (SANE_Int)(y1 - y0),
          "parameters before start %d x %d, expected %u x %u", p.pixels_per_line, p.lines,
          x1 - x0, y1 - y0);
    const SANE_Status started = sane_start(handle);
    CHECK(started == SANE_STATUS_GOOD, "start: %s", sane_strstatus(started));
    if (started == SANE_STATUS_GOOD) read_and_check(x0, y0, x1 - x0, y1 - y0, non_blocking,
                                                    sizes, nsizes);
    sane_cancel(handle);  /* as XSane, after every frame */
}

static void restart_after_cancel(void)
{
    set_area_mm(0, 0, 20, 20);
    const SANE_Status status = sane_start(handle);
    CHECK(status == SANE_STATUS_GOOD, "immediate start after cancel: %s", sane_strstatus(status));
    const int sizes[] = {4096};
    if (status == SANE_STATUS_GOOD) read_and_check(0, 0, px(20), px(20), 0, sizes, 1);
    sane_cancel(handle);
}

static int scenario_normal(void)
{
    find_options();
    SANE_Int info = 0;
    SANE_Word word = 0;
    /* XSane shows the backend's current value of a resolution
     * (xsane.c, resolution widget: SANE_ACTION_GET_VALUE) unless its saved
     * device settings (~/.sane/xsane/<vendor>:<model>.drc) restore another. */
    sane_control_option(handle, opt_res, SANE_ACTION_GET_VALUE, &word, NULL);
    CHECK(word == 300, "initial resolution %d", word);
    /* Intermediate integer values are now exact; out-of-range values clamp. */
    info = set_word(opt_res, 601, SANE_STATUS_GOOD);
    CHECK(!(info & SANE_INFO_INEXACT) && (info & SANE_INFO_RELOAD_PARAMS), "resolution info");
    sane_control_option(handle, opt_res, SANE_ACTION_GET_VALUE, &word, NULL);
    CHECK(word == 601, "resolution %d", word);
    info = set_word(opt_res, 1201, SANE_STATUS_GOOD);
    sane_control_option(handle, opt_res, SANE_ACTION_GET_VALUE, &word, NULL);
    CHECK((info & SANE_INFO_INEXACT) && word == 1200, "resolution %d", word);
    set_word(opt_res, 300, SANE_STATUS_GOOD);
    info = set_word(opt_brx, SANE_FIX(400.0), SANE_STATUS_GOOD);
    /* Already at the maximum: clamped (INEXACT), parameters unchanged. */
    CHECK((info & SANE_INFO_INEXACT) && !(info & SANE_INFO_RELOAD_PARAMS), "clamp info");
    sane_control_option(handle, opt_brx, SANE_ACTION_GET_VALUE, &word, NULL);
    CHECK(word == max_x, "clamped br-x %d", word);
    info = set_word(opt_brx, SANE_FIX(100.0), SANE_STATUS_GOOD);
    CHECK(!(info & SANE_INFO_INEXACT) && (info & SANE_INFO_RELOAD_PARAMS), "change info");
    info = set_word(opt_tly, SANE_FIX(-3.0), SANE_STATUS_GOOD);
    CHECK((info & SANE_INFO_INEXACT) && !(info & SANE_INFO_RELOAD_PARAMS), "negative clamp");
    CHECK(sane_control_option(handle, opt_mode, SANE_ACTION_SET_VALUE, "Halftone", &info) ==
          SANE_STATUS_INVAL, "unknown mode refused");
    {
        const SANE_Option_Descriptor* d = sane_get_option_descriptor(handle, opt_threshold);
        CHECK(!SANE_OPTION_IS_ACTIVE(d->cap), "threshold inactive in Color");
        set_word(opt_threshold, 100, SANE_STATUS_INVAL);
    }

    /* 1. Preview: whole surface, non-blocking reads via select(). */
    info = set_word(opt_preview, SANE_TRUE, SANE_STATUS_GOOD);
    const int preview_sizes[] = {32768};
    scan_area(0, 0, SANE_UNFIX(max_x), SANE_UNFIX(max_y), 1, preview_sizes, 1);
    set_word(opt_preview, SANE_FALSE, SANE_STATUS_GOOD);

    /* 2. A book page selected with the mouse; odd and tiny read sizes. */
    const int odd[] = {1, 2, 3, 7650, 32769, 5, 65536};
    scan_area(12.3, 20.7, 140.2, 230.9, 0, odd, 7);

    /* 3. Four corners plus the minimum practical extent at the far corner. */
    const int lines[] = {4096};
    scan_area(0, 0, 13, 13, 1, lines, 1);
    scan_area(SANE_UNFIX(max_x) - 13, 0, SANE_UNFIX(max_x), 13, 0, lines, 1);
    scan_area(0, SANE_UNFIX(max_y) - 13, 13, SANE_UNFIX(max_y), 0, lines, 1);
    scan_area(SANE_UNFIX(max_x) - 13, SANE_UNFIX(max_y) - 13, SANE_UNFIX(max_x),
              SANE_UNFIX(max_y), 1, lines, 1);
    scan_area(SANE_UNFIX(max_x) - 12.7, SANE_UNFIX(max_y) - 12.7, SANE_UNFIX(max_x),
              SANE_UNFIX(max_y), 0, lines, 1);

    /* 3b. Gray and Lineart pages: XSane reloads the options after a
     * mode change (threshold activity) and the parameters; both use the
     * hardware gray acquisition. */
    const int page[] = {8191, 3, 65536};
    info = 0;
    CHECK(sane_control_option(handle, opt_mode, SANE_ACTION_SET_VALUE,
                              (void*)SANE_VALUE_SCAN_MODE_GRAY, &info) == SANE_STATUS_GOOD &&
          (info & SANE_INFO_RELOAD_OPTIONS) && (info & SANE_INFO_RELOAD_PARAMS), "gray mode");
    find_options();
    frame_mode = MODE_GRAY;
    scan_area(12.3, 20.7, 140.2, 230.9, 1, page, 3);
    CHECK(sane_control_option(handle, opt_mode, SANE_ACTION_SET_VALUE,
                              (void*)BLACK_WHITE, &info) == SANE_STATUS_GOOD &&
          (info & SANE_INFO_RELOAD_OPTIONS), "black & white mode");
    find_options();
    CHECK(SANE_OPTION_IS_ACTIVE(sane_get_option_descriptor(handle, opt_threshold)->cap),
          "threshold active in Lineart");
    info = set_word(opt_threshold, 100, SANE_STATUS_GOOD);
    CHECK(!(info & SANE_INFO_RELOAD_PARAMS), "threshold does not change the parameters");
    frame_mode = MODE_BLACK_WHITE;
    frame_threshold = 100;
    scan_area(12.3, 20.7, 140.2, 230.9, 0, page, 3);      /* 1511 px: padded last byte */
    scan_area(0, 0, SANE_UNFIX(max_x), SANE_UNFIX(max_y), 1, preview_sizes, 1);
    CHECK(sane_control_option(handle, opt_mode, SANE_ACTION_SET_VALUE,
                              (void*)SANE_VALUE_SCAN_MODE_COLOR, &info) == SANE_STATUS_GOOD,
          "back to color");
    find_options();
    frame_mode = MODE_COLOR;

    /* 4. Invalid rectangles: refused, nothing started, nothing swapped. */
    set_area_mm(100, 100, 50, 150);
    CHECK(sane_start(handle) == SANE_STATUS_INVAL, "reversed x accepted");
    set_area_mm(100, 100, 100.01, 150);
    CHECK(sane_start(handle) == SANE_STATUS_INVAL, "zero-width accepted");
    SANE_Parameters p;
    CHECK(sane_get_parameters(handle, &p) == SANE_STATUS_GOOD && p.pixels_per_line == 0,
          "zero-width parameters %d", p.pixels_per_line);
    set_area_mm(0, 0, 12.6, 20);
    CHECK(sane_start(handle) == SANE_STATUS_INVAL, "under-minimum width accepted");

    /* 5. Options are refused while a frame is being delivered. */
    set_area_mm(0, 0, 20, 20);
    /* Hold the simulated raw transfer after its first publishable prefix. */
    char gate[] = "prefix-gate-XXXXXX";
    int gate_fd = mkstemp(gate);
    if (gate_fd < 0) return 1;
    close(gate_fd);
    if (unlink(gate) != 0 || setenv("OPTICBOOK4800_SIM_PREFIX_GATE", gate, 1) != 0 ||
        setenv("OPTICBOOK4800_SIM_PREFIX_BLOCKS", "1", 1) != 0) return 1;
    CHECK(sane_start(handle) == SANE_STATUS_GOOD, "start for busy test");
    SANE_Byte byte;
    SANE_Int got = 0;
    CHECK(sane_read(handle, &byte, 1, &got) == SANE_STATUS_GOOD && got == 1, "first byte");
    SANE_Word v = SANE_FIX(1.0);
    CHECK(sane_control_option(handle, opt_tlx, SANE_ACTION_SET_VALUE, &v, NULL) ==
          SANE_STATUS_DEVICE_BUSY, "option change during a frame accepted");
    /* 6. Cancellation in the middle of a frame. */
    sane_cancel(handle);
    CHECK(sane_read(handle, &byte, 1, &got) == SANE_STATUS_CANCELLED && got == 0,
          "read after cancel");
    CHECK(sane_get_parameters(handle, &p) == SANE_STATUS_GOOD && p.pixels_per_line == (SANE_Int)px(20),
          "parameters after cancel follow the options");
    FILE* release = fopen(gate, "w");
    if (!release) return 1;
    fclose(release);
    /* 7. Immediate cancellation: wait for safe termination. */
    set_area_mm(0, 0, 30, 30);
    /* The restart itself waits for the previous cancelled worker. */
    unsetenv("OPTICBOOK4800_SIM_PREFIX_GATE");
    unsetenv("OPTICBOOK4800_SIM_PREFIX_BLOCKS");
    SANE_Status restart = sane_start(handle);
    CHECK(restart == SANE_STATUS_GOOD, "start for cancel test");
    sane_cancel(handle);
    CHECK(sane_read(handle, &byte, 1, &got) == SANE_STATUS_CANCELLED, "cancelled read");
    restart_after_cancel();
    unlink(gate);
    return failures;
}

static int scenario_fault(void)
{
    /* $OPTICBOOK4800_SIM_FAULT=lock-fail:2: the second acquisition fails
     * after phase power. The frame is an I/O error; the journal is then
     * UNCERTAIN and every later start is refused before any hardware action. */
    find_options();
    const int sizes[] = {65536};
    scan_area(0, 0, 50, 50, 0, sizes, 1);
    set_area_mm(0, 0, 50, 50);
    CHECK(sane_start(handle) == SANE_STATUS_GOOD, "start of the failing scan");
    SANE_Byte buffer[64];
    SANE_Int got = -1;
    const SANE_Status status = sane_read(handle, buffer, sizeof buffer, &got);
    CHECK(status == SANE_STATUS_IO_ERROR && got == 0, "failing scan read: %s",
          sane_strstatus(status));
    sane_cancel(handle);
    CHECK(sane_start(handle) == SANE_STATUS_GOOD, "start read-only reinspection");
    CHECK(sane_read(handle, buffer, sizeof buffer, &got) == SANE_STATUS_IO_ERROR && got == 0,
          "uncertain warm controller allowed another scan");
    return failures;
}

static int scenario_resolutions(void)
{
    /* Successive scans at different resolutions in one process: the 600-dpi
     * profile rests with its own session; the next start (any resolution)
     * must recognize it and re-apply E1. Sizes only (pixels: scanimage). */
    find_options();
    static const struct { SANE_Word dpi; const char* mode; unsigned bpp; } scans[] = {
        {600, SANE_VALUE_SCAN_MODE_GRAY, 1}, {300, SANE_VALUE_SCAN_MODE_COLOR, 3},
        {600, SANE_VALUE_SCAN_MODE_COLOR, 3}, {100, SANE_VALUE_SCAN_MODE_GRAY, 1},
        {200, SANE_VALUE_SCAN_MODE_COLOR, 3}};
    for (size_t i = 0; i < sizeof scans / sizeof scans[0]; ++i) {
        SANE_Int info = 0;
        CHECK(sane_control_option(handle, opt_mode, SANE_ACTION_SET_VALUE,
                                  (void*)scans[i].mode, &info) == SANE_STATUS_GOOD, "mode");
        set_word(opt_res, scans[i].dpi, SANE_STATUS_GOOD);
        set_area_mm(0, 0, 12.7, 12.7);   /* 0.5 x 0.5 inch */
        SANE_Parameters p;
        sane_get_parameters(handle, &p);
        const SANE_Int w = scans[i].dpi / 2, h = scans[i].dpi / 2;
        CHECK(p.pixels_per_line == w && p.lines == h &&
              p.bytes_per_line == (SANE_Int)(w * scans[i].bpp),
              "parameters at %d dpi: %d x %d", scans[i].dpi, p.pixels_per_line, p.lines);
        CHECK(sane_start(handle) == SANE_STATUS_GOOD, "start at %d dpi", scans[i].dpi);
        size_t total = 0;
        SANE_Byte buffer[4096];
        for (;;) {
            SANE_Int got = 0;
            const SANE_Status status = sane_read(handle, buffer, sizeof buffer, &got);
            if (status == SANE_STATUS_EOF) break;
            CHECK(status == SANE_STATUS_GOOD, "read at %d dpi: %s", scans[i].dpi,
                  sane_strstatus(status));
            if (status != SANE_STATUS_GOOD) break;
            total += (size_t)got;
        }
        CHECK(total == (size_t)(p.bytes_per_line * p.lines), "frame bytes at %d dpi",
              scans[i].dpi);
        sane_cancel(handle);
    }
    return failures;
}

/* Writes the simulated scanner power ($OPTICBOOK4800_SIM_POWER_FILE). */
static void set_power(const char* state)
{
    const char* path = getenv("OPTICBOOK4800_SIM_POWER_FILE");
    FILE* file = path ? fopen(path, "w") : NULL;
    CHECK(file != NULL, "OPTICBOOK4800_SIM_POWER_FILE not writable");
    if (!file) return;
    fprintf(file, "%s\n", state);
    fclose(file);
}

static void check_options_kept(const SANE_Parameters* before, SANE_Word res)
{
    char mode[64] = {0};
    SANE_Word word = 0;
    SANE_Parameters now;
    CHECK(sane_control_option(handle, opt_mode, SANE_ACTION_GET_VALUE, mode, NULL) ==
              SANE_STATUS_GOOD && !strcmp(mode, SANE_VALUE_SCAN_MODE_GRAY),
          "mode after the power cycle: %s", mode);
    CHECK(sane_control_option(handle, opt_res, SANE_ACTION_GET_VALUE, &word, NULL) ==
              SANE_STATUS_GOOD && word == res, "resolution after the power cycle: %d", word);
    CHECK(sane_get_parameters(handle, &now) == SANE_STATUS_GOOD &&
              now.format == before->format && now.pixels_per_line == before->pixels_per_line &&
              now.lines == before->lines && now.bytes_per_line == before->bytes_per_line,
          "parameters changed across the power cycle");
}

static int scenario_power_cycle(void)
{
    /* The scanner is switched off at rest and on again while this handle
     * stays open (the frontend is not restarted). The options chosen before
     * are kept; a start while the scanner is off is refused before any
     * hardware action; the next start after power-on scans, the backend
     * initializing the cold controller as after any power cycle. */
    find_options();
    const int sizes[] = {65536};
    SANE_Int info = 0;
    CHECK(sane_control_option(handle, opt_mode, SANE_ACTION_SET_VALUE,
                              (void*)SANE_VALUE_SCAN_MODE_GRAY, &info) == SANE_STATUS_GOOD,
          "mode Gray");
    frame_mode = MODE_GRAY;
    set_word(opt_res, 300, SANE_STATUS_GOOD);
    const double area[4] = {20, 30, 70, 60};
    const unsigned x0 = px(area[0]), y0 = px(area[1]);
    const unsigned w = px(area[2]) - x0, h = px(area[3]) - y0;
    scan_area(area[0], area[1], area[2], area[3], 0, sizes, 1);      /* 1: cold E1 */
    SANE_Parameters before;
    CHECK(sane_get_parameters(handle, &before) == SANE_STATUS_GOOD, "parameters");

    set_power("off");
    const SANE_Device** devices = NULL;
    CHECK(sane_get_devices(&devices, SANE_FALSE) == SANE_STATUS_GOOD, "get_devices (off)");
    int listed = 0;
    for (int i = 0; devices && devices[i]; ++i)
        listed += !strncmp(devices[i]->name, "opticbook4800", 13);
    CHECK(listed == 0, "scanner listed while switched off");
    const SANE_Status refused = sane_start(handle);
    CHECK(refused == SANE_STATUS_IO_ERROR, "start while switched off: %s",
          sane_strstatus(refused));
    sane_cancel(handle);
    check_options_kept(&before, 300);

    set_power("on 1");                                               /* 2: cold again */
    CHECK(sane_get_devices(&devices, SANE_FALSE) == SANE_STATUS_GOOD, "get_devices (on)");
    CHECK(sane_start(handle) == SANE_STATUS_GOOD, "start after power-on");
    read_and_check(x0, y0, w, h, 1, sizes, 1);
    sane_cancel(handle);

    set_power("on 2");          /* 3: switched off and on while idle: cold again */
    check_options_kept(&before, 300);
    CHECK(sane_start(handle) == SANE_STATUS_GOOD, "start after an idle power cycle");
    read_and_check(x0, y0, w, h, 0, sizes, 1);
    sane_cancel(handle);

    frame_mode = MODE_COLOR;    /* 4: no power cycle: the rested session is reused */
    CHECK(sane_control_option(handle, opt_mode, SANE_ACTION_SET_VALUE,
                              (void*)SANE_VALUE_SCAN_MODE_COLOR, &info) == SANE_STATUS_GOOD,
          "mode Color");
    scan_area(area[0], area[1], area[2], area[3], 0, sizes, 1);
    return failures;
}

int main(int argc, char** argv)
{
    if (argc != 2) return 2;
    SANE_Int version = 0;
    CHECK(sane_init(&version, NULL) == SANE_STATUS_GOOD, "sane_init");
    const SANE_Device** devices = NULL;
    CHECK(sane_get_devices(&devices, SANE_FALSE) == SANE_STATUS_GOOD, "get_devices");
    const char* name = NULL;
    for (int i = 0; devices && devices[i]; ++i)
        if (!strncmp(devices[i]->name, "opticbook4800", 13)) name = devices[i]->name;
    CHECK(name != NULL, "device not listed");
    if (!name) return 1;
    CHECK(sane_open(name, &handle) == SANE_STATUS_GOOD, "open");
    SANE_Handle second;
    CHECK(sane_open(name, &second) != SANE_STATUS_GOOD, "second handle opened");
    const int result = !strcmp(argv[1], "fault") ? scenario_fault() :
                       !strcmp(argv[1], "resolutions") ? scenario_resolutions() :
                       !strcmp(argv[1], "power-cycle") ? scenario_power_cycle() :
                       scenario_normal();
    sane_close(handle);
    if (!strcmp(argv[1], "normal")) {
        /* 8. Close and reopen without power cycle: the next scan reuses the
         * rested session (journal E1_REAPPLY); different area again. */
        CHECK(sane_open(name, &handle) == SANE_STATUS_GOOD, "reopen");
        find_options();
        const int sizes[] = {12345};
        scan_area(100, 150, 215.9, 297.18, 1, sizes, 1);
        sane_close(handle);
    }
    sane_exit();
    if (failures) fprintf(stderr, "%d check(s) failed\n", failures);
    else printf("XSANE_LIKE_FRONTEND_OK %s\n", argv[1]);
    return failures ? 1 : 0;
    (void)result;
}
