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


class ScriptedSerial(FakeSerial):
    """Fake pyserial port: records writes, serves canned bytes."""

    def __init__(self, data: bytes = b""):
        super().__init__(data)
        self.written = b""
        self.closed = False

    def write(self, b):
        self.written += b

    def reset_input_buffer(self):
        pass

    def close(self):
        self.closed = True


class MainTests(unittest.TestCase):
    ARGS = ["--port", "/dev/ttyACM9", "--ready-timeout", "0.3", "--done-timeout", "0.3",
            "--esptool", "fake-esptool", "--", "0x0", "a.bin"]

    def run_main(self, ports, esptool_rc=0, args=None):
        made, calls = [], []

        def factory(_port):
            ser = ports[len(made)]
            made.append(ser)
            return ser

        def runner(cmd, cwd=None):
            calls.append((cmd, cwd))
            return esptool_rc

        rc = m.main(args or self.ARGS, serial_factory=factory, runner=runner,
                    getsize=lambda p: 1000)
        return rc, made, calls

    def test_forbidden_port_exits_before_serial(self):
        with self.assertRaises(SystemExit):
            m.main(["--port", "/dev/ttyUSB0", "--", "0x0", "a.bin"],
                   serial_factory=lambda p: self.fail("opened a forbidden port"),
                   runner=lambda *a, **k: self.fail("ran esptool"))

    def test_nak_returns_2_without_esptool(self):
        rc, made, calls = self.run_main([ScriptedSerial(b"$ESPFLASH:NAK:busy\n")])
        self.assertEqual(rc, 2)
        self.assertEqual(calls, [])
        self.assertIn(b"$ESPFLASH", made[0].written)
        self.assertTrue(made[0].closed)

    def test_no_reply_returns_2(self):
        rc, _, calls = self.run_main([ScriptedSerial(b"")])
        self.assertEqual((rc, calls), (2, []))

    def test_success_flow_and_esptool_command(self):
        ports = [ScriptedSerial(b"$ESPFLASH:READY\n"),
                 ScriptedSerial(b"$ESPFLASH:DONE,reason=idle,h2e=10,e2h=5,drop=0,rst=0\n")]
        rc, made, calls = self.run_main(ports)
        self.assertEqual(rc, 0)
        self.assertEqual(len(calls), 1)
        cmd = calls[0][0]
        self.assertEqual(cmd[0], "fake-esptool")
        self.assertIn("no_reset", cmd)
        self.assertEqual(cmd[cmd.index("--port") + 1], "/dev/ttyACM9")
        self.assertTrue(made[0].closed and made[1].closed)  # port free for esptool

    def test_done_drop_is_exit_4(self):
        ports = [ScriptedSerial(b"$ESPFLASH:READY\n"),
                 ScriptedSerial(b"$ESPFLASH:DONE,reason=idle,h2e=1,e2h=1,drop=3,rst=0\n")]
        self.assertEqual(self.run_main(ports)[0], 4)

    def test_done_rst_failure_is_exit_4(self):
        ports = [ScriptedSerial(b"$ESPFLASH:READY\n"),
                 ScriptedSerial(b"$ESPFLASH:DONE,reason=idle,h2e=1,e2h=1,drop=0,rst=-19\n")]
        self.assertEqual(self.run_main(ports)[0], 4)

    def test_done_cap_only_warns(self):
        ports = [ScriptedSerial(b"$ESPFLASH:READY\n"),
                 ScriptedSerial(b"$ESPFLASH:DONE,reason=cap,h2e=1,e2h=1,drop=0,rst=0\n")]
        self.assertEqual(self.run_main(ports)[0], 0)

    def test_no_done_is_exit_3(self):
        ports = [ScriptedSerial(b"$ESPFLASH:READY\n"), ScriptedSerial(b"")]
        self.assertEqual(self.run_main(ports)[0], 3)

    def test_esptool_failure_exit_code_wins(self):
        ports = [ScriptedSerial(b"$ESPFLASH:READY\n"),
                 ScriptedSerial(b"$ESPFLASH:DONE,reason=idle,h2e=1,e2h=1,drop=0,rst=0\n")]
        self.assertEqual(self.run_main(ports, esptool_rc=2)[0], 2)

    def test_parse_done_and_warnings(self):
        f = m.parse_done("$ESPFLASH:DONE,reason=idle,h2e=10,e2h=5,drop=0,rst=0")
        self.assertEqual(f, {"reason": "idle", "h2e": "10", "e2h": "5", "drop": "0", "rst": "0"})
        self.assertEqual(m.done_warnings(f), [])
        w = m.done_warnings({"reason": "cap", "drop": "2", "rst": "-1"})
        self.assertEqual(len(w), 3)


class SizeLimitTests(unittest.TestCase):
    """Sizes come from a fake getsize: no files are created or deleted."""

    @staticmethod
    def sizes(table):
        return lambda path: table[path]

    def test_image_files_pairs(self):
        self.assertEqual(m.image_files(["--flash_mode", "dio", "0x0", "a.bin", "0x10000", "b.bin"]),
                         ["a.bin", "b.bin"])

    def test_small_image_ok(self):
        self.assertEqual(m.check_image_size(["0x0", "a.bin"], None, False,
                                            self.sizes({"a.bin": 500_000})), 500_000)

    def test_sum_over_limit_refused(self):
        half = m.MAX_IMAGE_BYTES // 2 + 1
        with self.assertRaises(SystemExit) as cm:
            m.check_image_size(["0x0", "a.bin", "0x100000", "b.bin"], None, False,
                               self.sizes({"a.bin": half, "b.bin": half}))
        self.assertIn("--force", str(cm.exception))

    def test_force_allows(self):
        big = m.MAX_IMAGE_BYTES + 1
        self.assertEqual(m.check_image_size(["0x0", "a.bin"], None, True,
                                            self.sizes({"a.bin": big})), big)

    def test_main_refuses_before_opening_port(self):
        with self.assertRaises(SystemExit):
            m.main(["--port", "/dev/ttyACM9", "--", "0x0", "big.bin"],
                   serial_factory=lambda p: self.fail("opened the port"),
                   runner=lambda *a, **k: self.fail("ran esptool"),
                   getsize=lambda p: 4 * 1024 * 1024)

    def test_main_force_runs(self):
        ports = [ScriptedSerial(b"$ESPFLASH:READY\n"),
                 ScriptedSerial(b"$ESPFLASH:DONE,reason=idle,h2e=1,e2h=1,drop=0,rst=0\n")]
        made = []
        rc = m.main(["--port", "/dev/ttyACM9", "--force", "--ready-timeout", "0.3",
                     "--done-timeout", "0.3", "--esptool", "x", "--", "0x0", "big.bin"],
                    serial_factory=lambda p: made.append(1) or ports[len(made) - 1],
                    runner=lambda cmd, cwd=None: 0, getsize=lambda p: 4 * 1024 * 1024)
        self.assertEqual(rc, 0)

    def test_limit_below_cap_throughput(self):
        self.assertLess(m.MAX_IMAGE_BYTES, 115200 // 10 * 300)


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
