// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_BUILD_GATES_H
#define BACKEND_OPTICBOOK4800_BUILD_GATES_H

/** @file @brief Build-time capability dependencies for the runtime and test subsets. */
#if defined(OPTICBOOK4800_ENABLE_SCAN300_PROBE_USB) || \
    defined(OPTICBOOK4800_ENABLE_SCAN300_CAL_POSITION_USB) || \
    defined(OPTICBOOK4800_SANE_RECOVERY_VALIDATION)
#error "Historical probe modes are retired; use the standard SANE backend"
#endif

#if (defined(OPTICBOOK4800_ENABLE_SCAN300_FULL_USB) || \
     defined(OPTICBOOK4800_ENABLE_LOCK_POSITION_USB) || \
     defined(OPTICBOOK4800_ENABLE_SUCCESSIVE_SCAN_USB)) && \
    !defined(OPTICBOOK4800_ENABLE_SCAN300_USB)
#error "Full-area, LockPosition and successive scans require the scan transport"
#endif
#if defined(OPTICBOOK4800_ENABLE_HOME_RECOVERY_USB) && \
    !defined(OPTICBOOK4800_ENABLE_LOCK_POSITION_USB)
#error "HOME recovery requires LockPosition support"
#endif

#if defined(OPTICBOOK4800_ENABLE_SCAN300_USB)
#define OPTICBOOK4800_SCAN300_ANY_USB 1
#endif
#if defined(OPTICBOOK4800_ENABLE_SCAN300_FULL_USB) && \
    defined(OPTICBOOK4800_ENABLE_LOCK_POSITION_USB) && \
    defined(OPTICBOOK4800_ENABLE_SUCCESSIVE_SCAN_USB)
#define OPTICBOOK4800_STANDARD_RUNTIME 1
#endif

#endif
