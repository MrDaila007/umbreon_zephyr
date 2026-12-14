import hashlib, hmac, io, os, sys, unittest
from unittest import mock

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools"))
import esp_ota


class AuthHeaders(unittest.TestCase):
    def test_matches_reference_hmac(self):
        nonce = bytes(range(100, 116))
        sha, auth = esp_ota.auth_headers(bytes(range(32)), "test-key-1234", nonce.hex())
        self.assertEqual(sha, hashlib.sha256(bytes(range(32))).hexdigest())
        want = hmac.new(b"test-key-1234", nonce + hashlib.sha256(bytes(range(32))).digest(),
                        hashlib.sha256).hexdigest()
        self.assertEqual(auth, want)
        self.assertEqual(len(auth), 64)

    def test_bad_nonce_rejected(self):
        with self.assertRaises(ValueError):
            esp_ota.auth_headers(b"x", "k", "00")


class KeyHandling(unittest.TestCase):
    def test_key_from_env_and_file_without_touching_disk(self):
        self.assertIsNone(esp_ota.load_key(None, {}))
        self.assertEqual(esp_ota.load_key(None, {esp_ota.KEY_ENV: "abc"}), "abc")
        m = mock.mock_open(read_data="filekey\nsecond line\n")
        self.assertEqual(esp_ota.load_key("keyfile", {esp_ota.KEY_ENV: "env"}, opener=m), "filekey")
        m.assert_called_once_with("keyfile", "r", encoding="utf-8")

    def test_key_file_permission_warning(self):
        self.assertIsNone(esp_ota.key_file_warning(0o600))
        self.assertIsNone(esp_ota.key_file_warning(0o400))
        self.assertIn("accessible", esp_ota.key_file_warning(0o644))
        self.assertIn("accessible", esp_ota.key_file_warning(0o660))

    def test_main_refuses_without_key(self):
        with mock.patch.dict(os.environ, {}, clear=True):
            self.assertEqual(esp_ota.main(["x.bin"]), 2)

    def test_key_not_a_cli_option(self):
        with self.assertRaises(SystemExit):
            esp_ota.main(["x.bin", "--key", "secret"])


class FakeSock:
    def __init__(self, chunks):
        self.chunks = list(chunks)
        self.sent = b""
        self.closed = False

    def sendall(self, b):
        self.sent += b

    def recv(self, n):
        return self.chunks.pop(0) if self.chunks else b""  # b"" = EOF

    def close(self):
        self.closed = True


class WsHello(unittest.TestCase):
    def hello(self, chunks):
        sock = FakeSock(chunks)
        with mock.patch("socket.create_connection", return_value=sock):
            r = esp_ota.ws_hello("h")
        self.assertTrue(sock.closed)
        return r

    def test_reads_text_frame(self):
        text = b"# hello ESP=1.1.0 (abc) dev heap=1/2"
        head = b"HTTP/1.1 101 Switching Protocols\r\n\r\n"
        self.assertEqual(self.hello([head, bytes([0x81, len(text)]) + text]), text.decode())

    def test_eof_does_not_spin(self):
        self.assertIsNone(self.hello([]))                                    # closed at once
        self.assertIsNone(self.hello([b"HTTP/1.1 101 x\r\n"]))                # EOF inside headers
        self.assertIsNone(self.hello([b"HTTP/1.1 101 x\r\n\r\n"]))            # EOF before the frame
        self.assertIsNone(self.hello([b"HTTP/1.1 101 x\r\n\r\n", b"\x81\x7e\x01"]))  # EOF in ext length
        self.assertIsNone(self.hello([b"HTTP/1.1 101 x\r\n\r\n\x81\x10abc"]))  # EOF in the payload

    def test_connect_failure(self):
        with mock.patch("socket.create_connection", side_effect=OSError("down")):
            self.assertIsNone(esp_ota.ws_hello("h"))

    def test_label_parsing(self):
        self.assertEqual(esp_ota.hello_label("# x — connected, ESP=1.1.0 (abc1234) dev heap=2/1"),
                         "1.1.0 (abc1234) dev")
        self.assertEqual(esp_ota.hello_label("ESP=1.0.0 (abc) dev+dirty"), "1.0.0 (abc) dev+dirty")
        self.assertIsNone(esp_ota.hello_label(None))
        self.assertIsNone(esp_ota.hello_label("nothing"))


class FakeResp:
    def __init__(self, status, body):
        self.status, self._body = status, body

    def read(self):
        return self._body


class FakeConn:
    """In-memory HTTPConnection: serves a nonce, then the upload (optionally
    breaking the pipe mid-send, as the ESP does when it rejects early)."""
    break_on_send = False
    nonce = "00112233445566778899aabbccddeeff"

    def __init__(self, host, port, timeout=None):
        self.timeout, self.path, self.headers, self.sent = timeout, None, {}, 0

    def request(self, method, path):
        self.path = path

    def putrequest(self, method, path, **kw):
        self.path = path

    def putheader(self, k, v):
        self.headers[k] = v

    def endheaders(self):
        pass

    def send(self, data):
        if FakeConn.break_on_send:
            raise BrokenPipeError()
        self.sent += len(data)

    def getresponse(self):
        if self.path == "/ota/nonce":
            return FakeResp(200, FakeConn.nonce.encode())
        return FakeResp(403, b"authentication failed")

    def close(self):
        pass


class Upload(unittest.TestCase):
    def test_timeout_is_long_enough_for_lkg_and_erase(self):
        self.assertGreaterEqual(esp_ota.TIMEOUT_S, 120)
        seen = []
        orig = FakeConn.__init__
        def spy(self, host, port, timeout=None):
            seen.append(timeout)
            orig(self, host, port, timeout)
        with mock.patch.object(FakeConn, "__init__", spy), \
                mock.patch("http.client.HTTPConnection", FakeConn):
            esp_ota.upload("h", 80, b"\xe9" * 10, "k", progress=False)
        self.assertTrue(all(t >= 120 for t in seen), seen)

    def test_headers_include_nonce_and_auth(self):
        captured = {}
        class Spy(FakeConn):
            def endheaders(self):
                captured.update(self.headers)
        with mock.patch("http.client.HTTPConnection", Spy):
            esp_ota.upload("h", 80, b"\xe9" * 10, "k", progress=False)
        self.assertEqual(captured["X-OTA-Nonce"], FakeConn.nonce)
        sha, auth = esp_ota.auth_headers(b"\xe9" * 10, "k", FakeConn.nonce)
        self.assertEqual(captured["X-SHA256"], sha)
        self.assertEqual(captured["X-OTA-Auth"], auth)

    def test_reply_is_read_after_a_send_error(self):
        FakeConn.break_on_send = True
        try:
            with mock.patch("http.client.HTTPConnection", FakeConn):
                status, body = esp_ota.upload("h", 80, b"\xe9" * 5000, "k", progress=False)
        finally:
            FakeConn.break_on_send = False
        self.assertEqual((status, body), (403, "authentication failed"))


class NonceRetry(unittest.TestCase):
    def test_retries_on_429_then_succeeds(self):
        replies = [429, 429, 200]
        sleeps = []
        class Conn(FakeConn):
            def getresponse(self):
                st = replies.pop(0)
                return FakeResp(st, FakeConn.nonce.encode() if st == 200 else b"nonce rate limited")
        with mock.patch("http.client.HTTPConnection", Conn):
            n = esp_ota.fetch_nonce("h", 80, sleep=sleeps.append)
        self.assertEqual(n, FakeConn.nonce)
        self.assertEqual(len(sleeps), 2)

    def test_gives_up_after_the_last_try(self):
        class Conn(FakeConn):
            def getresponse(self):
                return FakeResp(429, b"nonce rate limited")
        with mock.patch("http.client.HTTPConnection", Conn):
            with self.assertRaises(RuntimeError):
                esp_ota.fetch_nonce("h", 80, tries=3, sleep=lambda s: None)


class SameVersion(unittest.TestCase):
    def run_main(self, before, after, extra=()):
        image = io.BytesIO(b"\xe9" + b"\0" * 20)
        hellos = iter([before])
        with mock.patch.dict(os.environ, {esp_ota.KEY_ENV: "k"}), \
                mock.patch("builtins.open", mock.mock_open(read_data=image.getvalue())), \
                mock.patch.object(esp_ota, "ws_hello", lambda *a, **k: next(hellos)), \
                mock.patch.object(esp_ota, "upload", return_value=(200, "OK")), \
                mock.patch.object(esp_ota, "wait_for_hello", return_value=after):
            return esp_ota.main(["x.bin"] + list(extra))

    def test_unchanged_version_fails_by_default(self):
        self.assertEqual(self.run_main("hi ESP=1.1.0 (abc) dev heap=9/8", "hi ESP=1.1.0 (abc) dev heap=7/6"), 1)

    def test_changed_version_passes(self):
        self.assertEqual(self.run_main("hi ESP=1.1.0 (abc) dev", "hi ESP=1.1.1 (def) dev"), 0)

    def test_allow_same_and_expect(self):
        same = ("hi ESP=1.1.0 (abc) dev", "hi ESP=1.1.0 (abc) dev")
        self.assertEqual(self.run_main(*same, extra=["--allow-same"]), 0)
        self.assertEqual(self.run_main(*same, extra=["--expect", "1.1.0"]), 0)
        self.assertEqual(self.run_main(*same, extra=["--expect", "9.9.9"]), 1)


if __name__ == "__main__":
    unittest.main()
