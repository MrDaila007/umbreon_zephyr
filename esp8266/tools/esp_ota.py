#!/usr/bin/env python3
"""Upload an ESP8266 bridge firmware image over WiFi (POST /ota).

    UMBREON_OTA_KEY=<key> python3 tools/esp_ota.py build/umbreon_esp_web.bin
    python3 tools/esp_ota.py image.bin --key-file ~/.umbreon_ota_key --host 192.168.4.1

The key (OTA_KEY in the ESP's include/wifi_config.h) is read from the
UMBREON_OTA_KEY environment variable or --key-file, never from the command
line, and is never printed. Only the Python standard library is used.
"""
import argparse
import base64
import hashlib
import hmac
import http.client
import os
import re
import socket
import struct
import sys
import time

CHUNK = 1024
KEY_ENV = "UMBREON_OTA_KEY"
PLACEHOLDER = "CHANGE-ME-OTA-KEY"


TIMEOUT_S = 120  # ensure_lkg hashing plus the flash erase can take tens of seconds


def key_file_warning(mode):
    """Warning text when a key file is readable by group/others, else None."""
    if mode & 0o077:
        return "warning: key file is group/world accessible (mode %o); chmod 600 it" % (mode & 0o777)
    return None


def load_key(key_file, environ=None, opener=open):
    """Key from --key-file (first line) or the environment; None if absent."""
    environ = os.environ if environ is None else environ
    if key_file:
        with opener(key_file, "r", encoding="utf-8") as f:
            key = f.readline().rstrip("\r\n")
    else:
        key = environ.get(KEY_ENV, "")
    return key or None


def auth_headers(image, key, nonce_hex):
    """X-SHA256 / X-OTA-Auth values: sha256(image) and
    HMAC-SHA256(key, nonce || sha256(image)); the nonce comes from GET /ota/nonce."""
    nonce = bytes.fromhex(nonce_hex)
    if len(nonce) != 16:
        raise ValueError("nonce must be 16 bytes")
    digest = hashlib.sha256(image).digest()
    mac = hmac.new(key.encode("utf-8"), nonce + digest, hashlib.sha256).digest()
    return digest.hex(), mac.hex()


def fetch_nonce(host, port, timeout=TIMEOUT_S, tries=5, sleep=time.sleep):
    """Ask the device for its single-use upload nonce (valid about 30 s). The
    device issues at most one per second (HTTP 429): retry a few times."""
    for attempt in range(tries):
        conn = http.client.HTTPConnection(host, port, timeout=timeout)
        try:
            conn.request("GET", "/ota/nonce")
            resp = conn.getresponse()
            body = resp.read().decode("ascii", "replace").strip()
        finally:
            conn.close()
        if resp.status != 429 or attempt == tries - 1:
            break
        sleep(1.2)
    if resp.status != 200:
        raise RuntimeError("nonce request failed: HTTP %d: %s" % (resp.status, body))
    if len(body) != 32 or any(c not in "0123456789abcdefABCDEF" for c in body):
        raise RuntimeError("unexpected nonce reply: %r" % body[:64])
    return body


def upload(host, port, image, key, timeout=TIMEOUT_S, progress=True):
    nonce_hex = fetch_nonce(host, port, timeout)
    sha_hex, auth_hex = auth_headers(image, key, nonce_hex)
    conn = http.client.HTTPConnection(host, port, timeout=timeout)
    conn.putrequest("POST", "/ota", skip_accept_encoding=True)
    conn.putheader("Content-Length", str(len(image)))
    conn.putheader("X-SHA256", sha_hex)
    conn.putheader("X-OTA-Nonce", nonce_hex)
    conn.putheader("X-OTA-Auth", auth_hex)
    conn.putheader("Content-Type", "application/octet-stream")
    conn.endheaders()
    sent = 0
    try:
        while sent < len(image):
            conn.send(image[sent:sent + CHUNK])
            sent += min(CHUNK, len(image) - sent)
            if progress and (sent % (CHUNK * 32) == 0 or sent == len(image)):
                print("\rsent %d / %d bytes (%d%%)" % (sent, len(image), 100 * sent // len(image)),
                      end="", file=sys.stderr, flush=True)
    except (BrokenPipeError, ConnectionResetError):
        print("\nconnection closed by the ESP while sending (rejected?); reading its reply",
              file=sys.stderr)
    if progress:
        print(file=sys.stderr)
    try:
        resp = conn.getresponse()
        body = resp.read().decode("utf-8", "replace").strip()
    except (OSError, http.client.HTTPException) as e:
        raise RuntimeError("no HTTP reply from the ESP after the upload: %s" % e)
    finally:
        conn.close()
    return resp.status, body


def _recv(sock, n=512):
    data = sock.recv(n)
    if not data:
        raise EOFError("connection closed")
    return data


def ws_hello(host, port=81, timeout=5):
    """First text frame the bridge sends after the WebSocket handshake, or None
    (connection failed or closed early)."""
    try:
        s = socket.create_connection((host, port), timeout=timeout)
    except OSError:
        return None
    try:
        nonce = base64.b64encode(os.urandom(16)).decode()
        s.sendall(("GET / HTTP/1.1\r\nHost: %s:%d\r\nUpgrade: websocket\r\n"
                   "Connection: Upgrade\r\nSec-WebSocket-Key: %s\r\n"
                   "Sec-WebSocket-Version: 13\r\n\r\n" % (host, port, nonce)).encode())
        buf = b""
        while b"\r\n\r\n" not in buf:
            buf += _recv(s)
        head, _, rest = buf.partition(b"\r\n\r\n")
        if b" 101 " not in head.split(b"\r\n")[0]:
            return None
        while len(rest) < 2:
            rest += _recv(s)
        n = rest[1] & 0x7F
        off = 2
        if n == 126:
            while len(rest) < 4:
                rest += _recv(s)
            n, off = struct.unpack(">H", rest[2:4])[0], 4
        while len(rest) < off + n:
            rest += _recv(s)
        return rest[off:off + n].decode("utf-8", "replace")
    except (OSError, EOFError):
        return None
    finally:
        s.close()


def hello_label(hello):
    """Version label (without the heap suffix) of a WS hello line, or None."""
    if not hello:
        return None
    m = re.search(r"ESP=(.+?)(?: heap=\d+/\d+)?$", hello)
    return m.group(1).strip() if m else None


def wait_for_hello(host, wait_s, down_first=True):
    """Wait for the ESP to reboot and answer again; returns the hello line or None."""
    deadline = time.time() + wait_s
    time.sleep(2.0)  # let it actually go down
    while time.time() < deadline:
        hello = ws_hello(host)
        if hello:
            return hello
        time.sleep(1.0)
    return None


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0], allow_abbrev=False)
    ap.add_argument("image", help="firmware .bin (build/umbreon_esp_web.bin)")
    ap.add_argument("--host", default="192.168.4.1")
    ap.add_argument("--port", type=int, default=80)
    ap.add_argument("--key-file", help="file whose first line is the OTA key (default: env %s)" % KEY_ENV)
    ap.add_argument("--wait", type=int, default=60, help="seconds to wait for the ESP to come back")
    ap.add_argument("--no-wait", action="store_true")
    ap.add_argument("--expect", help="text that must appear in the WS hello line after the update (e.g. 1.1.0)")
    ap.add_argument("--allow-same", action="store_true",
                    help="do not fail when the version after the reboot equals the one before")
    args = ap.parse_args(argv)

    if args.key_file:
        try:
            warn = key_file_warning(os.stat(args.key_file).st_mode)
        except OSError:
            warn = None
        if warn:
            print(warn, file=sys.stderr)
    key = load_key(args.key_file)
    if not key:
        print("error: no OTA key: set %s or pass --key-file" % KEY_ENV, file=sys.stderr)
        return 2
    if key == PLACEHOLDER:
        print("error: the OTA key is still the placeholder", file=sys.stderr)
        return 2
    with open(args.image, "rb") as f:
        image = f.read()
    if not image or image[0] != 0xE9:
        print("error: %s is not an ESP image (first byte != 0xE9)" % args.image, file=sys.stderr)
        return 2

    before = ws_hello(args.host)
    print("before: %s" % (before or "(no WS hello)"))
    print("uploading %s (%d bytes) to http://%s:%d/ota" % (args.image, len(image), args.host, args.port))
    try:
        status, body = upload(args.host, args.port, image, key)
    except (OSError, http.client.HTTPException, RuntimeError) as e:
        print("error: upload failed: %s" % e, file=sys.stderr)
        return 1
    print("response: HTTP %d: %s" % (status, body))
    if status != 200:
        return 1
    if args.no_wait:
        return 0

    print("waiting up to %d s for the ESP to reboot ..." % args.wait)
    hello = wait_for_hello(args.host, args.wait)
    if not hello:
        print("error: ESP did not come back (it rolls back to the old image after a few failed boots)",
              file=sys.stderr)
        return 1
    print("after:  %s" % hello)
    if args.expect and args.expect not in hello:
        print("error: expected %r in the hello line" % args.expect, file=sys.stderr)
        return 1
    if not args.expect and not args.allow_same:
        old, new = hello_label(before), hello_label(hello)
        if old and new and old == new:
            print("error: version after the reboot equals the one before (%s): the update was "
                  "rolled back or the image is unchanged; pass --allow-same to accept" % new,
                  file=sys.stderr)
            return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
