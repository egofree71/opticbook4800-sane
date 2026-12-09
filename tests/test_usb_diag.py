# SPDX-License-Identifier: GPL-2.0-or-later

"""Build and execute the OpticBook 4800 USB diagnostic without USB access."""

from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
CORE = ROOT / "tools" / "opticbook4800_usb_diag_core.cpp"
MAIN = ROOT / "tools" / "opticbook4800_usb_diag.cpp"
TEST = ROOT / "tests" / "usb" / "opticbook4800_usb_diag_core.cpp"
FAKE = ROOT / "tests" / "usb" / "mock_libusb.cpp"


@unittest.skipUnless(shutil.which("g++"), "g++ required for offline C++ probe tests")
class UsbDiagnosticTests(unittest.TestCase):
    def test_core_and_default_cli(self):
        with tempfile.TemporaryDirectory() as folder:
            binary = Path(folder) / "probe_core"
            subprocess.run(
                ["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror",
                 str(CORE), str(TEST), "-o", str(binary)],
                check=True, capture_output=True, text=True,
            )
            subprocess.run([str(binary)], check=True, capture_output=True, text=True)

            cli = Path(folder) / "probe_cli"
            subprocess.run(
                ["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror",
                 str(CORE), str(MAIN), "-o", str(cli)],
                check=True, capture_output=True, text=True,
            )
            plan = subprocess.run([str(cli)], check=True, capture_output=True, text=True)
            self.assertEqual(plan.stdout.count("bmRequestType=0xc0"), 4)
            for marker in ("REG41", "REG40", "REG06", "USB-core 0x00"):
                self.assertIn(marker, plan.stdout)
            blocked = subprocess.run(
                [str(cli), "--live", "--confirm-07b3-1301"],
                capture_output=True, text=True,
            )
            self.assertEqual(blocked.returncode, 2)
            self.assertIn("disabled at compile time", blocked.stderr)
            blocked_full = subprocess.run(
                [str(cli), "--live-status", "--confirm-07b3-1301"],
                capture_output=True, text=True,
            )
            self.assertEqual(blocked_full.returncode, 2)
            self.assertIn("disabled at compile time", blocked_full.stderr)
            blocked_snapshot = subprocess.run(
                [str(cli), "--live-snapshot", "--confirm-07b3-1301"],
                capture_output=True, text=True,
            )
            self.assertEqual(blocked_snapshot.returncode, 2)
            self.assertIn("disabled at compile time", blocked_snapshot.stderr)
            inspect = subprocess.run(
                [str(cli), "--inspect", "--confirm-07b3-1301"],
                capture_output=True, text=True,
            )
            self.assertEqual(inspect.returncode, 2)
            self.assertIn("disabled at compile time", inspect.stderr)

    def test_live_path_with_temporary_stub(self):
        """Build and execute the live branch against a fake libusb library."""
        header = r'''
#ifndef STUB_LIBUSB_H
#define STUB_LIBUSB_H
#include <stdint.h>
#include <sys/types.h>
#ifdef __cplusplus
extern "C" {
#endif
struct libusb_context;
struct libusb_device;
struct libusb_device_handle;
typedef struct libusb_context libusb_context;
typedef struct libusb_device libusb_device;
typedef struct libusb_device_handle libusb_device_handle;
struct libusb_device_descriptor { uint8_t bLength, bDescriptorType;
    uint16_t bcdUSB; uint8_t bDeviceClass, bDeviceSubClass, bDeviceProtocol;
    uint8_t bMaxPacketSize0; uint16_t idVendor, idProduct, bcdDevice;
    uint8_t iManufacturer, iProduct, iSerialNumber, bNumConfigurations; };
struct libusb_interface_descriptor { uint8_t bLength, bDescriptorType,
    bInterfaceNumber, bAlternateSetting, bNumEndpoints, bInterfaceClass,
    bInterfaceSubClass, bInterfaceProtocol, iInterface; };
struct libusb_interface { const struct libusb_interface_descriptor* altsetting;
    int num_altsetting; };
struct libusb_config_descriptor { uint8_t bLength, bDescriptorType;
    uint16_t wTotalLength; uint8_t bNumInterfaces, bConfigurationValue;
    uint8_t iConfiguration, bmAttributes, MaxPower;
    const struct libusb_interface* interface; };
#define LIBUSB_SUCCESS 0
int libusb_init(libusb_context**);
void libusb_exit(libusb_context*);
ssize_t libusb_get_device_list(libusb_context*, libusb_device***);
void libusb_free_device_list(libusb_device**, int);
int libusb_get_device_descriptor(libusb_device*, struct libusb_device_descriptor*);
uint8_t libusb_get_bus_number(libusb_device*);
uint8_t libusb_get_device_address(libusb_device*);
int libusb_get_active_config_descriptor(libusb_device*, struct libusb_config_descriptor**);
void libusb_free_config_descriptor(struct libusb_config_descriptor*);
int libusb_open(libusb_device*, libusb_device_handle**);
void libusb_close(libusb_device_handle*);
int libusb_kernel_driver_active(libusb_device_handle*, int);
int libusb_control_transfer(libusb_device_handle*, uint8_t, uint8_t,
    uint16_t, uint16_t, unsigned char*, uint16_t, unsigned int);
#ifdef __cplusplus
}
#endif
#endif
'''
        with tempfile.TemporaryDirectory() as folder:
            include_dir = Path(folder) / "libusb-1.0"
            include_dir.mkdir()
            (include_dir / "libusb.h").write_text(header, encoding="utf-8")
            binary = Path(folder) / "fake_live"
            subprocess.run(
                ["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror",
                 "-DOPTICBOOK4800_ENABLE_LIVE_USB", "-I", folder,
                 '-DOPTICBOOK4800_DIAG_FIXTURE_DIRECTORY="' + folder + '"',
                 str(ROOT / 'sane/backend/opticbook4800/opticbook4800_scan_journal.cpp'),
                 str(CORE), str(MAIN), str(FAKE), "-o", str(binary)],
                check=True, capture_output=True, text=True,
            )
            # The fake ensures the exact request sequence, timeout and IN-only
            # direction, while emulating a real handle and kernel-driver check.
            import os
            for mode, expected_exit, expected_opens, expected_reads in (
                ("normal", 0, 1, 1),
                ("timeout", 1, 1, 1),
                ("short", 1, 1, 1),
                ("bad_marker", 1, 1, 1),
                ("bound_driver", 1, 1, 0),
                ("unknown_driver", 1, 1, 0),
                ("config_error", 1, 1, 0),
                ("empty_interface", 1, 1, 0),
                ("missing_altsetting", 1, 1, 0),
                ("open_error", 1, 1, 0),
                ("missing", 1, 0, 0),
                ("duplicate", 1, 0, 0),
                ("descriptor_error", 1, 0, 0),
            ):
                with self.subTest(mode=mode):
                    env = dict(os.environ, OB_FAKE_MODE=mode)
                    result = subprocess.run(
                        [str(binary), "--live", "--confirm-07b3-1301"],
                        capture_output=True, text=True, env=env,
                    )
                    self.assertEqual(result.returncode, expected_exit, result.stderr)
                    self.assertIn(f"opens={expected_opens}", result.stderr)
                    self.assertIn(f"controls={expected_reads}", result.stderr)
                    self.assertIn("invalid=0", result.stderr)
                    self.assertIn(f"closes={int(expected_opens > 0 and mode != 'open_error')}",
                                  result.stderr)
                    if mode == "normal":
                        self.assertIn("REG41 = 0xf8", result.stdout)
                        self.assertNotIn("REG40 =", result.stdout)
            for mode, exit_code, count in (
                ("normal", 0, 4),
                ("timeout", 1, 1),
                ("short", 1, 1),
                ("bad_marker", 1, 1),
                ("late_timeout", 1, 3),
                ("late_short", 1, 3),
                ("late_bad_marker", 1, 3),
                ("bound_driver", 1, 0),
            ):
                with self.subTest(full_mode=mode):
                    result = subprocess.run(
                        [str(binary), "--live-status", "--confirm-07b3-1301"],
                        capture_output=True, text=True,
                        env=dict(os.environ, OB_FAKE_MODE=mode),
                    )
                    self.assertEqual(result.returncode, exit_code, result.stderr)
                    self.assertIn(f"controls={count}", result.stderr)
                    self.assertIn("invalid=0", result.stderr)
                    self.assertIn("closes=1", result.stderr)
                    if mode == "normal":
                        for name, value in (("REG41", "f8"), ("REG40", "01"),
                                            ("REG06", "02"), ("USB-core 0x00", "03")):
                            self.assertIn(f"{name} = 0x{value}", result.stdout)
                    else:
                        self.assertNotIn("REG40 =", result.stdout)
            for mode, expected_exit in (("normal", 0), ("missing", 1),
                                        ("duplicate", 1), ("descriptor_error", 1)):
                with self.subTest(inspect_mode=mode):
                    inspect = subprocess.run(
                        [str(binary), "--inspect", "--confirm-07b3-1301"],
                        capture_output=True, text=True,
                        env=dict(os.environ, OB_FAKE_MODE=mode),
                    )
                    self.assertEqual(inspect.returncode, expected_exit, inspect.stderr)
                    self.assertIn("opens=0 controls=0 invalid=0 closes=0", inspect.stderr)
                    if mode == "normal":
                        self.assertIn("USB bus 7, address 12", inspect.stdout)
                        self.assertIn("device not opened", inspect.stdout)
            for mode, code, count in (("snapshot", 0, 26), ("snapshot_bad_marker", 1, 21),
                                      ("bound_driver", 1, 0)):
                with self.subTest(snapshot_mode=mode):
                    result = subprocess.run(
                        [str(binary), "--live-snapshot", "--confirm-07b3-1301"],
                        capture_output=True, text=True, env=dict(os.environ, OB_FAKE_MODE=mode),
                    )
                    self.assertEqual(result.returncode, code, result.stderr)
                    self.assertIn(f"controls={count} invalid=0", result.stderr)
                    if code == 0:
                        self.assertEqual(result.stdout.count("raw controller report"), 26)
                        self.assertIn("REGA6 = 0xa6", result.stdout)
                        self.assertIn("REGA7 = 0xa7", result.stdout)
                    else:
                        self.assertNotIn("raw controller report", result.stdout)
            plan = subprocess.run(
                [str(binary), "--plan"], capture_output=True, text=True,
                env=dict(os.environ, OB_FAKE_MODE="normal"),
            )
            self.assertEqual(plan.returncode, 0)
            self.assertIn("--live reads REG41 only", plan.stdout)
            self.assertNotIn("FAKE opens=", plan.stderr)
            blocked = subprocess.run(
                [str(binary), "--live"], capture_output=True, text=True,
                env=dict(os.environ, OB_FAKE_MODE="normal"),
            )
            self.assertEqual(blocked.returncode, 2)
            self.assertNotIn("FAKE opens=", blocked.stderr)


    def test_no_prohibited_libusb_operations(self):
        # Static tripwire, not a substitute for independent source review.
        source = MAIN.read_text(encoding="utf-8")
        for name in (
            "libusb_set_configuration", "libusb_reset_device",
            "libusb_claim_interface", "libusb_detach_kernel_driver",
            "libusb_set_auto_detach_kernel_driver", "libusb_bulk_transfer",
            "libusb_interrupt_transfer", "libusb_control_transfer(handle_, 0x40",
        ):
            self.assertNotIn(name + "(", source)
        self.assertEqual(source.count("libusb_control_transfer("), 1)



if __name__ == "__main__":
    unittest.main()
