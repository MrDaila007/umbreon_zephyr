#!/usr/bin/env python3
"""Host tests for tools/esp_flash_via_rp.py pure helpers (no hardware)."""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import esp_flash_via_rp as m  # noqa: E402


class FakeSerial:
    def __init__(self, data: bytes):
        self.data = bytearray(data)

    def read(self, n):
        out = bytes(self.data[:n])
        del self.data[:n]
        return out


class Tests(unittest.TestCase):
    def test_refuses_ttyusb0(self):
        with self.assertRaises(SystemExit):
            m.check_port("/dev/ttyUSB0", False)

    def test_force_allows_ttyusb0(self):
        m.check_port("/dev/ttyUSB0", True)

    def test_probe_port_ok(self):
        m.check_port("/dev/ttyACM0", False)

    def test_esptool_args_no_reset_115200(self):
        a = m.build_esptool_args("/dev/ttyACM0", ["0x0", "a.bin"], None)
        self.assertEqual(a[a.index("--baud") + 1], "115200")
        self.assertEqual(a[a.index("--before") + 1], "no_reset")
        self.assertEqual(a[a.index("--after") + 1], "no_reset")
        self.assertIn("write_flash", a)
        self.assertEqual(a[-2:], ["0x0", "a.bin"])

    def test_argfile(self):
        a = m.build_esptool_args("/dev/ttyACM0", [], "build/flash_args")
        self.assertEqual(a[-1], "@flash_args")

    def test_wait_for_skips_noise(self):
        ser = FakeSerial(b"log line\r\n$ESPFLASH:READY\n")
        seen = []
        got = m.wait_for(ser, (m.READY, m.NAK), 1.0, seen.append)
        self.assertEqual(got, "$ESPFLASH:READY")
        self.assertEqual(seen, ["log line"])

    def test_wait_for_nak(self):
        ser = FakeSerial(b"$ESPFLASH:NAK:busy\n")
        self.assertEqual(m.wait_for(ser, (m.READY, m.NAK), 1.0, print), "$ESPFLASH:NAK:busy")

    def test_wait_for_timeout(self):
        self.assertIsNone(m.wait_for(FakeSerial(b""), (m.DONE,), 0.2, print))


if __name__ == "__main__":
    unittest.main()
