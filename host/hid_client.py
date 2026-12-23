#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Send one order to the dongle and print its reply.

    python hid_client.py PORT status
    python hid_client.py PORT text --peer aa:bb:cc:dd:ee:ff --set text="Hello"
    python hid_client.py PORT key --set usage=4 --set mods=2
"""
import argparse
import itertools
import json
import sys
import time


class Dongle:
    def __init__(self, port, timeout=8.0):
        self.port, self.timeout, self._ids = port, timeout, itertools.count(1)

    @classmethod
    def open(cls, name, **kw):
        import serial

        s = serial.Serial()
        s.port, s.baudrate, s.timeout = name, 115200, 0.2
        # On boards with a USB-UART bridge these lines reset the ESP32.
        s.dtr = s.rts = False
        s.open()
        return cls(s, **kw)

    def request(self, op, **params):
        rid = next(self._ids)
        self.port.write((json.dumps({"op": op, "id": rid, **params}) + "\n").encode())
        deadline, buf = time.monotonic() + self.timeout, b""
        while time.monotonic() < deadline:
            buf += self.port.readline()
            if not buf.endswith(b"\n"):
                continue
            line, buf = buf, b""
            try:
                msg = json.loads(line)
            except ValueError:
                continue
            # Events and replies to other orders share the same stream.
            if isinstance(msg, dict) and msg.get("id") == rid:
                return msg
        raise TimeoutError(f"no reply to {op!r} in {self.timeout} s")


def parse_value(text):
    try:
        return json.loads(text)
    except ValueError:
        return text


def main():
    ap = argparse.ArgumentParser(description="Send one order to the dongle.")
    ap.add_argument("port", help="COM5, /dev/ttyUSB0, /dev/cu.usbmodem...")
    ap.add_argument("op")
    ap.add_argument("--peer", help="iPhone address, from the status reply")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    a = ap.parse_args()
    params = {k: parse_value(v) for k, v in (x.split("=", 1) for x in a.set)}
    if a.op == "text" and "text" in params:
        params["text"] = str(params["text"])
    if a.peer:
        params["peer"] = a.peer
    reply = Dongle.open(a.port).request(a.op, **params)
    print(json.dumps(reply, indent=2, ensure_ascii=False))
    return 0 if reply.get("ok") else 1


if __name__ == "__main__":
    sys.exit(main())
