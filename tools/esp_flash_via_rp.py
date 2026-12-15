#!/usr/bin/env python3
"""Flash the ESP8266 WiFi bridge THROUGH the car's RP2350 (bench build only).

Needs the optional GP20 -> ESP RST and GP21 -> ESP D3 wires and a bench
firmware (CONFIG_APP_ESP_FLASH_BRIDGE=y, `make build-bench`). See
docs/esp-flash-via-rp.md.

Flow:
  1. open the Debug Probe UART (default /dev/ttyACM0, 115200), send $ESPFLASH,
     wait for $ESPFLASH:READY (the car is now a raw UART0 <-> UART1 bridge and
     the ESP sits in its ROM bootloader);
  2. close the port and run esptool on the same port at 115200 with
     --before no_reset --after no_reset (the RP resets the ESP afterwards;
     the underscore spellings are the documented ones of esptool 2.x-4.x and
     still accepted, with a deprecation warning, by 5.x; esptool was not
     installed where this was written, so re-check `esptool write_flash --help`);
  3. reopen the port and wait for $ESPFLASH:DONE (the car resets the ESP, so it
     boots the new firmware, and restores normal operation).

Size limit: the car ends a session after 5 min and the link is 115200 baud
(~11.5 KB/s), so the image files must total at most ~3.1 MB (--force overrides).
esptool compression (-z) must stay on: it is the default with the stub
(esptool.py of the ESP8266 RTOS SDK: compress unless --no-stub/-u is given);
do not pass --no-compress/-u/--no-stub.

Usage:
  esp_flash_via_rp.py [--port /dev/ttyACM0] --flash-args esp8266/build/flash_args
  esp_flash_via_rp.py -- 0x0 boot.bin 0x10000 app.bin     # explicit esptool args
"""

from __future__ import annotations

import argparse
import os
import shlex
import shutil
import subprocess
import sys
import time
from typing import Callable, Sequence

try:
    import serial  # type: ignore
except Exception:  # pragma: no cover
    serial = None

DEFAULT_PORT = "/dev/ttyACM0"
BAUD = 115200  # fixed: the bridge never changes baud, so neither may esptool
# Session cap of the car (ESP_SESSION_CAP_MS = 5 min) vs. line speed: 115200
# 8N1 is 11520 B/s, so at most ~3.46 MB cross the bridge in one session. Keep
# 10 % for SLIP framing/escapes, erase pauses and the stub upload.
SESSION_CAP_S = 300
MAX_IMAGE_BYTES = int(BAUD / 10 * SESSION_CAP_S * 0.9)
UNCOMPRESSED_FLAGS = ("-u", "--no-compress", "--no-stub")
FORBIDDEN_PORTS = ("/dev/ttyUSB0",)  # owner's unrelated device
READY = "$ESPFLASH:READY"
DONE = "$ESPFLASH:DONE"
NAK = "$ESPFLASH:NAK"


def check_port(port: str, force: bool) -> None:
    """Refuse ports that must not be touched unless explicitly forced."""
    real = os.path.realpath(port)
    if (port in FORBIDDEN_PORTS or real in FORBIDDEN_PORTS) and not force:
        raise SystemExit(
            f"refusing {port}: not the Debug Probe port (use --force-port to override)"
        )


def esptool_command(esptool: str | None) -> list[str]:
    """esptool launcher: explicit --esptool, esptool.py/esptool on PATH, else -m esptool."""
    if esptool:
        return shlex.split(esptool)
    for name in ("esptool.py", "esptool"):
        path = shutil.which(name)
        if path:
            return [path]
    return [sys.executable, "-m", "esptool"]


def build_esptool_args(port: str, flash_args: Sequence[str], flash_args_file: str | None) -> list[str]:
    """Arguments after the esptool launcher. Pure; no reset on either side."""
    args = [
        "--port", port,
        "--baud", str(BAUD),
        "--before", "no_reset",
        "--after", "no_reset",
        "write_flash",
    ]
    if flash_args_file:
        args.append("@" + os.path.basename(flash_args_file))
    args.extend(flash_args)
    return args


def image_files(tokens: Sequence[str]) -> list[str]:
    """File names that follow a flash offset (0x...) in esptool write_flash args."""
    files = []
    for i, tok in enumerate(tokens[:-1]):
        if tok.lower().startswith("0x"):
            try:
                int(tok, 16)
            except ValueError:
                continue
            files.append(tokens[i + 1])
    return files


def total_image_bytes(tokens: Sequence[str], cwd: str | None, getsize=os.path.getsize) -> int:
    """Sum of the image file sizes named in tokens (relative to cwd)."""
    total = 0
    for name in image_files(tokens):
        path = name if os.path.isabs(name) or cwd is None else os.path.join(cwd, name)
        try:
            total += getsize(path)
        except OSError as exc:
            raise SystemExit(f"cannot stat image {path}: {exc}")
    return total


def read_flash_args_tokens(path: str) -> list[str]:
    with open(path, encoding="utf-8") as fh:
        return shlex.split(fh.read(), comments=True)


def check_image_size(tokens: Sequence[str], cwd: str | None, force: bool,
                     getsize=os.path.getsize) -> int:
    """Refuse an image the car's 5 min session cap could cut off mid-write."""
    total = total_image_bytes(tokens, cwd, getsize)
    if total > MAX_IMAGE_BYTES and not force:
        raise SystemExit(
            f"refusing: images total {total} bytes, more than the ~{MAX_IMAGE_BYTES} bytes that fit "
            f"in the car's {SESSION_CAP_S} s session at {BAUD} baud (use --force to override)"
        )
    return total


def read_line(ser, deadline: float) -> str | None:
    """One text line from ser before the monotonic deadline, else None."""
    buf = bytearray()
    while time.monotonic() < deadline:
        b = ser.read(1)
        if not b:
            continue
        if b in (b"\n", b"\r"):
            if buf:
                return buf.decode("ascii", errors="replace").strip()
            continue
        buf.extend(b)
    return None


def wait_for(ser, prefixes: Sequence[str], timeout: float, echo: Callable[[str], None]) -> str | None:
    """Return the first line starting with any prefix, or None on timeout."""
    deadline = time.monotonic() + timeout
    while True:
        line = read_line(ser, deadline)
        if line is None:
            return None
        if any(line.startswith(p) for p in prefixes):
            return line
        echo(line)


def parse_done(line: str) -> dict[str, str]:
    """'$ESPFLASH:DONE,reason=idle,h2e=1,e2h=2,drop=0,rst=0' -> {'reason': 'idle', ...}."""
    fields: dict[str, str] = {}
    for part in line.split(",")[1:]:
        key, _, value = part.partition("=")
        if key:
            fields[key] = value
    return fields


def done_warnings(fields: dict[str, str]) -> list[str]:
    """Human-readable problems reported by the car in its DONE line."""
    out = []
    try:
        if int(fields.get("drop", "0")) > 0:
            out.append(f"bridge dropped {fields['drop']} byte(s): the flash may be corrupt, flash again")
    except ValueError:
        out.append("unparsable drop= field in DONE")
    if fields.get("reason") == "cap":
        out.append("session hit the 5 min cap: the flash may have been cut off")
    elif fields.get("reason") == "no_traffic":
        out.append("no traffic reached the ESP before the session ended")
    try:
        if int(fields.get("rst", "0")) != 0:
            out.append(f"the car could not reset the ESP (rst={fields['rst']}): send $ESPRST or power-cycle")
    except ValueError:
        out.append("unparsable rst= field in DONE")
    return out


def open_port(port: str, retries: int = 20, factory=None):
    last: Exception | None = None
    factory = factory or (lambda p: serial.Serial(p, BAUD, timeout=0.1))
    for _ in range(retries):
        try:
            return factory(port)
        except Exception as exc:  # port may re-enumerate briefly
            last = exc
            time.sleep(0.25)
    raise SystemExit(f"cannot open {port}: {last}")


def main(argv: Sequence[str] | None = None, serial_factory=None, runner=None,
         getsize=os.path.getsize) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=DEFAULT_PORT, help="Debug Probe UART (default %(default)s)")
    ap.add_argument("--flash-args", metavar="FILE",
                    help="esptool @argfile (e.g. esp8266/build/flash_args); esptool runs in its directory")
    ap.add_argument("--esptool", help="esptool launcher command (default: esptool.py / esptool / python -m esptool)")
    ap.add_argument("--force-port", action="store_true", help="allow ports normally refused (/dev/ttyUSB0)")
    ap.add_argument("--force", action="store_true",
                    help=f"flash even if the images exceed the ~{MAX_IMAGE_BYTES} byte session limit")
    ap.add_argument("--ready-timeout", type=float, default=10.0)
    ap.add_argument("--done-timeout", type=float, default=60.0,
                    help="max wait for $ESPFLASH:DONE after esptool (car idle exit is 45 s; default %(default)s s)")
    ap.add_argument("flash_extra", nargs="*", help="after --: raw esptool write_flash arguments")
    ns = ap.parse_args(argv)

    if not ns.flash_args and not ns.flash_extra:
        ap.error("give --flash-args FILE or, after --, the esptool offset/file pairs")
    if serial is None and serial_factory is None:
        raise SystemExit("pyserial missing: pip install pyserial")
    check_port(ns.port, ns.force_port)

    cwd = None
    if ns.flash_args:
        if not os.path.isfile(ns.flash_args):
            raise SystemExit(f"flash args file not found: {ns.flash_args}")
        cwd = os.path.dirname(os.path.abspath(ns.flash_args))
    tokens = list(ns.flash_extra)
    if ns.flash_args:
        tokens = read_flash_args_tokens(ns.flash_args) + tokens
    if any(t in UNCOMPRESSED_FLAGS for t in tokens):
        print("WARNING: uncompressed transfer requested; keep esptool compression on "
              "(the default with the stub) so the image fits the session cap", file=sys.stderr)
    check_image_size(tokens, cwd, ns.force, getsize)
    cmd = esptool_command(ns.esptool) + build_esptool_args(ns.port, ns.flash_extra, ns.flash_args)

    echo = lambda line: print(f"  car: {line}")
    ser = open_port(ns.port, factory=serial_factory)
    ser.reset_input_buffer()
    ser.write(b"\n$ESPFLASH\n")
    reply = wait_for(ser, (READY, NAK), ns.ready_timeout, echo)
    ser.close()
    if reply is None:
        print("no reply to $ESPFLASH: needs a bench build with CONFIG_APP_ESP_FLASH_BRIDGE=y "
              "and the probe UART on UART0", file=sys.stderr)
        return 2
    if reply.startswith(NAK):
        print(f"car refused: {reply} (stop the car / check GP20,GP21 wiring)", file=sys.stderr)
        return 2
    print("car: bridge READY, running:", " ".join(shlex.quote(c) for c in cmd), flush=True)

    rc = (runner or subprocess.call)(cmd, cwd=cwd)

    # The car leaves the bridge after 45 s of silence even if esptool failed.
    ser = open_port(ns.port, factory=serial_factory)
    done = wait_for(ser, (DONE,), ns.done_timeout, echo)
    ser.close()
    warnings: list[str] = []
    if done:
        print(f"car: {done}")
        warnings = done_warnings(parse_done(done))
    else:
        print(f"car: no $ESPFLASH:DONE within {ns.done_timeout:.0f} s. The ESP may still be in its "
              "ROM bootloader: send $ESPRST on the probe UART (or power-cycle the car).",
              file=sys.stderr)
    for w in warnings:
        print(f"WARNING: {w}", file=sys.stderr)
    if rc != 0:
        print(f"esptool failed (exit {rc})", file=sys.stderr)
        return rc
    if not done:
        return 3
    return 4 if any(w.startswith(("bridge dropped", "the car could not")) for w in warnings) else 0


if __name__ == "__main__":
    sys.exit(main())
