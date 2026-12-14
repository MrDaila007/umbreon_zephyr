import hashlib, hmac, os, sys, tempfile, unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools"))
import esp_ota


class AuthHeaders(unittest.TestCase):
    def test_matches_reference_hmac(self):
        sha, auth = esp_ota.auth_headers(bytes(range(32)), "test-key-1234")
        self.assertEqual(sha, hashlib.sha256(bytes(range(32))).hexdigest())
        # same vector as the firmware host test (test_hmac_known_vectors uses sha=bytes(range(32)))
        want = hmac.new(b"test-key-1234", hashlib.sha256(bytes(range(32))).digest(), hashlib.sha256).hexdigest()
        self.assertEqual(auth, want)
        self.assertEqual(len(auth), 64)

    def test_key_from_env_and_file(self):
        self.assertIsNone(esp_ota.load_key(None, {}))
        self.assertEqual(esp_ota.load_key(None, {esp_ota.KEY_ENV: "abc"}), "abc")
        with tempfile.NamedTemporaryFile("w", delete=False) as f:
            f.write("filekey\nsecond line\n")
        try:
            self.assertEqual(esp_ota.load_key(f.name, {esp_ota.KEY_ENV: "env"}), "filekey")
        finally:
            os.unlink(f.name)

    def test_main_refuses_without_key(self):
        os.environ.pop(esp_ota.KEY_ENV, None)
        self.assertEqual(esp_ota.main(["x.bin"]), 2)

    def test_key_not_a_cli_option(self):
        with self.assertRaises(SystemExit):
            esp_ota.main(["x.bin", "--key", "secret"])


if __name__ == "__main__":
    unittest.main()
