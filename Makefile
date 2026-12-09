# SPDX-License-Identifier: GPL-2.0-or-later

# All targets are offline and never open a USB scanner.
PYTHON ?= python3

FAST_TESTS = \
 tests/test_calibration_math.py tests/test_shading_layout.py \
 tests/test_usbmon_capture.py

.PHONY: test-fast test-safety test-full

test-fast:
	$(PYTHON) -m unittest $(FAST_TESTS) -q

# Compiles C++ simulations and checks interlocks / failure handling, not hardware.
test-safety:
	$(PYTHON) -m unittest discover -s tests -p 'test_lock_position.py' -q
	$(PYTHON) -m unittest discover -s tests -p 'test_usb_transport.py' -q
	$(PYTHON) -m unittest discover -s tests -p 'test_scan_journal.py' -q

test-full:
	$(PYTHON) -m unittest discover -s tests -q
