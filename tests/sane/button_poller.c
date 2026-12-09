// SPDX-License-Identifier: GPL-2.0-or-later

/*
 * Polling SANE frontend for the button sensors, offline tests only.
 *
 * Linked against the system libsane (`dll`), it loads the SIMULATION build
 * of libsane-opticbook4800.so.1 and behaves like a button-aware frontend in
 * one process: it polls button-color/-gray/-bw/-delete every PERIOD ms and,
 * on a color/gray/bw press, sets the mode of that button, keeps the
 * resolution given on the command line, runs one complete scan (start, read
 * to EOF, cancel) and resumes polling. The simulated endpoint
 * ($OPTICBOOK4800_SIM_BUTTONS) supplies the presses; the backend logs every
 * endpoint read ($OPTICBOOK4800_SIM_BUTTON_LOG).
 *
 * Prints one line per event: "PRESS <option> <cycle>", "SCAN <mode> <dpi>
 * <pixels>x<lines> <bytes>", and finally "POLLER_DONE <cycles>".
 * Usage: button_poller <cycles> <period-ms> <dpi>
 */
#include <sane/sane.h>
#include <sane/saneopts.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static const char* const kNames[4] = {"button-color", "button-gray", "button-bw", "button-delete"};
static const char* const kModes[3] = {"Color", "Gray", "Lineart"};

static SANE_Int find_option(SANE_Handle h, const char* name)
{
    SANE_Int count = 0;
    if (sane_control_option(h, 0, SANE_ACTION_GET_VALUE, &count, NULL) != SANE_STATUS_GOOD)
        return -1;
    for (SANE_Int i = 1; i < count; ++i) {
        const SANE_Option_Descriptor* d = sane_get_option_descriptor(h, i);
        if (d && d->name && strcmp(d->name, name) == 0) return i;
    }
    return -1;
}

static void sleep_ms(long ms)
{
    struct timespec t = {ms / 1000, (ms % 1000) * 1000000L};
    nanosleep(&t, NULL);
}

int main(int argc, char** argv)
{
    if (argc != 4) return 2;
    const int cycles = atoi(argv[1]);
    const long period = atol(argv[2]);
    SANE_Word dpi = atoi(argv[3]);
    SANE_Int version = 0;
    SANE_Handle h = NULL;
    if (sane_init(&version, NULL) != SANE_STATUS_GOOD ||
        sane_open("opticbook4800", &h) != SANE_STATUS_GOOD) {
        fprintf(stderr, "cannot open the device\n");
        return 1;
    }
    SANE_Int buttons[4], mode = find_option(h, SANE_NAME_SCAN_MODE);
    SANE_Int resolution = find_option(h, SANE_NAME_SCAN_RESOLUTION);
    for (int b = 0; b < 4; ++b) {
        buttons[b] = find_option(h, kNames[b]);
        const SANE_Option_Descriptor* d = buttons[b] > 0 ? sane_get_option_descriptor(h, buttons[b])
                                                          : NULL;
        if (!d || !SANE_OPTION_IS_ACTIVE(d->cap) || SANE_OPTION_IS_SETTABLE(d->cap) ||
            !(d->cap & SANE_CAP_HARD_SELECT)) {
            fprintf(stderr, "sensor %s missing or not an active read-only sensor\n", kNames[b]);
            return 1;
        }
    }
    if (sane_control_option(h, resolution, SANE_ACTION_SET_VALUE, &dpi, NULL) != SANE_STATUS_GOOD)
        return 1;
    static SANE_Byte buffer[65536];
    for (int cycle = 1; cycle <= cycles; ++cycle) {
        int pressed = -1;
        for (int b = 0; b < 4; ++b) {
            SANE_Word value = SANE_FALSE;
            if (sane_control_option(h, buttons[b], SANE_ACTION_GET_VALUE, &value, NULL) !=
                SANE_STATUS_GOOD)
                return 1;
            if (value == SANE_TRUE) {
                printf("PRESS %s %d\n", kNames[b], cycle);
                if (pressed < 0) pressed = b;
            }
        }
        if (pressed >= 0 && pressed < 3) {
            char name[32];
            strcpy(name, kModes[pressed]);
            if (sane_control_option(h, mode, SANE_ACTION_SET_VALUE, name, NULL) != SANE_STATUS_GOOD)
                return 1;
            SANE_Parameters p;
            long total = 0;
            SANE_Status s = sane_start(h);
            if (s == SANE_STATUS_GOOD && sane_get_parameters(h, &p) == SANE_STATUS_GOOD) {
                SANE_Int got = 0;
                while ((s = sane_read(h, buffer, sizeof buffer, &got)) == SANE_STATUS_GOOD)
                    total += got;
                SANE_Word now = 0;
                sane_control_option(h, resolution, SANE_ACTION_GET_VALUE, &now, NULL);
                printf("SCAN %s %d %dx%d %ld %s\n", kModes[pressed], now, p.pixels_per_line,
                       p.lines, total, s == SANE_STATUS_EOF ? "EOF" : sane_strstatus(s));
            } else {
                printf("SCAN %s refused %s\n", kModes[pressed], sane_strstatus(s));
            }
            sane_cancel(h);
        }
        fflush(stdout);
        sleep_ms(period);
    }
    sane_close(h);
    sane_exit();
    printf("POLLER_DONE %d\n", cycles);
    return 0;
}
