// SPDX-License-Identifier: GPL-2.0-or-later

/*
 * Thread cancellation during a button read, offline tests only.
 *
 * A frontend can cancel its polling threads (pthread_cancel).
 * This program polls button-color in a thread and cancels that
 * thread at pseudo-random times, ITERATIONS times. The SIMULATION backend
 * makes each endpoint read last $OPTICBOOK4800_SIM_BUTTON_READ_MS and logs
 * "<n> begin" then "<n> <result>" ($OPTICBOOK4800_SIM_BUTTON_LOG): a read cut
 * short would leave a "begin" alone. Prints "CANCELLED_DURING_READ <k>" (how
 * many cancellations arrived while a read was in progress) and
 * "CANCEL_DONE". Usage: button_cancel <iterations> <log-file>
 */
#include <sane/sane.h>

#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static SANE_Handle g_handle;
static SANE_Int g_option = -1;

static void* poll_thread(void* unused)
{
    (void)unused;
    for (;;) {
        SANE_Word value = SANE_FALSE;
        sane_control_option(g_handle, g_option, SANE_ACTION_GET_VALUE, &value, NULL);
        pthread_testcancel();
        struct timespec pause = {0, 5 * 1000000L};
        nanosleep(&pause, NULL);
    }
    return NULL;
}

/* True when the last line of the log is a "begin": a read is in progress. */
static int read_in_progress(const char* path)
{
    FILE* file = fopen(path, "r");
    char line[128], last[128] = "";
    if (!file) return 0;
    while (fgets(line, sizeof line, file)) strcpy(last, line);
    fclose(file);
    return strstr(last, " begin") != NULL;
}

int main(int argc, char** argv)
{
    if (argc != 3) return 2;
    const int iterations = atoi(argv[1]);
    SANE_Int version = 0, count = 0;
    if (sane_init(&version, NULL) != SANE_STATUS_GOOD ||
        sane_open("opticbook4800", &g_handle) != SANE_STATUS_GOOD)
        return 1;
    sane_control_option(g_handle, 0, SANE_ACTION_GET_VALUE, &count, NULL);
    for (SANE_Int i = 1; i < count; ++i) {
        const SANE_Option_Descriptor* d = sane_get_option_descriptor(g_handle, i);
        if (d && d->name && strcmp(d->name, "button-color") == 0) g_option = i;
    }
    if (g_option < 0) return 1;
    srand(4800);
    int during = 0;
    for (int i = 0; i < iterations; ++i) {
        pthread_t thread;
        if (pthread_create(&thread, NULL, poll_thread, NULL) != 0) return 1;
        struct timespec pause = {0, (60 + rand() % 400) * 1000000L};
        nanosleep(&pause, NULL);
        during += read_in_progress(argv[2]);
        pthread_cancel(thread);
        pthread_join(thread, NULL);
    }
    SANE_Word value = SANE_FALSE;   /* the handle still works afterwards */
    if (sane_control_option(g_handle, g_option, SANE_ACTION_GET_VALUE, &value, NULL) !=
        SANE_STATUS_GOOD)
        return 1;
    sane_close(g_handle);
    sane_exit();
    printf("CANCELLED_DURING_READ %d\nCANCEL_DONE\n", during);
    return 0;
}
