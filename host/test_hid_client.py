# SPDX-License-Identifier: MIT
import json
import unittest

from hid_client import Dongle


class FakePort:
    def __init__(self, chunks):
        self.chunks, self.sent = list(chunks), []

    def write(self, data):
        self.sent.append(json.loads(data))

    def readline(self):
        return self.chunks.pop(0) if self.chunks else b""


class DongleTest(unittest.TestCase):
    def test_skips_events_noise_and_other_replies(self):
        port = FakePort([b'{"event":"boot"}\n', b"noise\n", b'{"ok":true,"id":9}\n', b'{"ok":tr', b'ue,"id":1}\n'])
        self.assertEqual(Dongle(port).request("ping", peer="aa"), {"ok": True, "id": 1})
        self.assertEqual(port.sent, [{"op": "ping", "id": 1, "peer": "aa"}])

    def test_timeout(self):
        with self.assertRaises(TimeoutError):
            Dongle(FakePort([]), timeout=0.05).request("ping")


if __name__ == "__main__":
    unittest.main()
