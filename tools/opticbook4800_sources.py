# SPDX-License-Identifier: GPL-2.0-or-later

"""Maintained C++ link inputs shared by Linux tools, the SANE backend and tests.

SOURCES is the standard acquisition runtime (sane/backend/opticbook4800/).
SANE_SOURCES are the SANE adapter units (paths relative to the repository
root) linked with SOURCES into libsane-opticbook4800.so.1. Importing this
module never compiles code or opens USB.
"""

SOURCES = (
    'opticbook4800.cpp',
    'opticbook4800_acquisition.cpp',
    'opticbook4800_adaptive_threshold.cpp',
    'opticbook4800_afe_feedback.cpp',
    'opticbook4800_afe_gain.cpp',
    'opticbook4800_afe_usb.cpp',
    'opticbook4800_bulk_source.cpp',
    'opticbook4800_calibration.cpp',
    'opticbook4800_calibration_control.cpp',
    'opticbook4800_calibration_usb.cpp',
    'opticbook4800_e1_core.cpp',
    'opticbook4800_home_recovery_runtime.cpp',
    'opticbook4800_image_modes.cpp',
    'opticbook4800_image_usb.cpp',
    'opticbook4800_lock_position.cpp',
    'opticbook4800_motor_tables.cpp',
    'opticbook4800_scan_control.cpp',
    'opticbook4800_scan_diagnostics.cpp',
    'opticbook4800_scan_journal.cpp',
    'opticbook4800_scan_observer.cpp',
    'opticbook4800_scan_owner.cpp',
    'opticbook4800_scan_pipeline.cpp',
    'opticbook4800_scan_runtime.cpp',
    'opticbook4800_scan_setup.cpp',
    'opticbook4800_scan_usb_port.cpp',
    'opticbook4800_shading.cpp',
    'opticbook4800_shading_usb.cpp',
    'opticbook4800_usb_transport.cpp',
)

SANE_SOURCES = (
    'sane/standalone/opticbook4800_sane_backend.cpp',
    'sane/standalone/opticbook4800_sane_device.cpp',
    'sane/standalone/opticbook4800_material_acquirer.cpp',
)
