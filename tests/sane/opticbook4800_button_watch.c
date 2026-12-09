// SPDX-License-Identifier: GPL-2.0-or-later

/*
 * opticbook4800_button_watch: read-only watcher of the front-panel buttons,
 * for checking native SANE sensor access (docs/HARDWARE.md,
 * "Physical buttons").
 *
 * A SANE frontend that only opens the opticbook4800 device and reads its
 * four sensor options every PERIOD ms for SECONDS seconds, printing each
 * press with its time. It never sets an option, never calls sane_start()
 * and writes no file: no scan, no motor command, nothing moved. The backend
 * itself logs every event code it reads ("button event 0xNN (...)" or
 * "... not recognized"), including the confirmed Delete code 0x40.
 *
 * Build: gcc -std=c99 -D_DEFAULT_SOURCE -Wall -Wextra -o button-watch \
 *            tests/sane/opticbook4800_button_watch.c -lsane
 * Usage: button-watch [SECONDS [PERIOD_MS]]   (defaults 120 and 250; Ctrl-C
 *        ends early and still closes the device)
 */
#include <sane/sane.h>
#include <sane/saneopts.h>

#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static volatile sig_atomic_t g_stop = 0;

static void on_signal(int number)
{
    (void)number;
    g_stop = 1;
}

static double now_s(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (double)t.tv_sec + (double)t.tv_nsec / 1e9;
}

int main(int argc, char** argv)
{
    static const char* const names[4] = {"button-color", "button-gray", "button-bw",
                                         "button-delete"};
    const long seconds = argc > 1 ? atol(argv[1]) : 120;
    const long period = argc > 2 ? atol(argv[2]) : 250;
    if (seconds <= 0 || seconds > 3600 || period < 50 || period > 1000) {
        fprintf(stderr, "usage: %s [SECONDS 1..3600 [PERIOD_MS 50..1000]]\n", argv[0]);
        return 2;
    }
    struct sigaction action;
    memset(&action, 0, sizeof action);
    action.sa_handler = on_signal;
    sigaction(SIGINT, &action, NULL);
    sigaction(SIGTERM, &action, NULL);

    SANE_Int version = 0;
    SANE_Handle handle = NULL;
    if (sane_init(&version, NULL) != SANE_STATUS_GOOD) return 1;
    if (sane_open("opticbook4800", &handle) != SANE_STATUS_GOOD) {
        fprintf(stderr, "cannot open opticbook4800\n");
        sane_exit();
        return 1;
    }
    SANE_Int count = 0, options[4] = {-1, -1, -1, -1};
    sane_control_option(handle, 0, SANE_ACTION_GET_VALUE, &count, NULL);
    for (SANE_Int i = 1; i < count; ++i) {
        const SANE_Option_Descriptor* d = sane_get_option_descriptor(handle, i);
        for (int b = 0; b < 4 && d && d->name; ++b)
            if (strcmp(d->name, names[b]) == 0 && SANE_OPTION_IS_ACTIVE(d->cap) &&
                !SANE_OPTION_IS_SETTABLE(d->cap))
                options[b] = i;
    }
    int status = 0;
    for (int b = 0; b < 4; ++b) {
        if (options[b] < 0) {
            fprintf(stderr, "%s missing or inactive: check the installed standard backend.\n", names[b]);
            status = 1;
        }
    }
    const double start = now_s();
    if (status == 0) printf("watching the buttons for %ld s (Ctrl-C to stop)\n", seconds);
    fflush(stdout);
    while (status == 0 && !g_stop && now_s() - start < (double)seconds) {
        for (int b = 0; b < 4; ++b) {
            SANE_Word value = SANE_FALSE;
            if (sane_control_option(handle, options[b], SANE_ACTION_GET_VALUE, &value, NULL) ==
                    SANE_STATUS_GOOD && value == SANE_TRUE)
                printf("%9.3f s  PRESS %s\n", now_s() - start, names[b]);
        }
        fflush(stdout);
        struct timespec pause = {period / 1000, (period % 1000) * 1000000L};
        nanosleep(&pause, NULL);
    }
    sane_close(handle);
    sane_exit();
    if (status == 0) printf("WATCH_DONE\n");
    return status;
}
