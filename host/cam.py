#!/usr/bin/env python3
"""Serial protocol for the camera firmware, plus a small command line tool.

  cam.py id | probe | init | shot out.png | reg 0x12 | reg 0x12 0x0c
"""
import collections
import struct
import sys
import time

import numpy as np
import serial
from PIL import Image

PORT = "/dev/ttyACM0"
BAUD = 2_000_000
WIDTH, HEIGHT = 160, 120
FRAME_BYTES = WIDTH * HEIGHT * 2
PINS = "VSYNC HREF PCLK D0 D1 D2 D3 D4 D5 D6 D7 XCLK".split()
CAPTURE_STATUS = {0: "ok", 1: "no frame end", 2: "overrun", 3: "sync error"}


class Camera:
    def __init__(self, port=PORT, baud=BAUD):
        self.ser = serial.Serial(port, baud, timeout=5, exclusive=True)

    def command(self, cmd, *args):
        """Send a command and return (status, payload)."""
        self.ser.reset_input_buffer()
        self.ser.write(bytes([ord(cmd), *args]))
        window = b""
        skipped = 0
        while window != b"\xa5\x5aCM":
            b = self.ser.read(1)
            if not b or skipped > 200_000:
                raise TimeoutError(f"no answer to '{cmd}'")
            window = (window + b)[-4:]
            skipped += 1
        kind, status, length = struct.unpack("<BBI", self._exact(6))
        if kind != ord(cmd) or length > FRAME_BYTES + 4:
            raise IOError("bad packet header")
        payload = self._exact(length)
        if struct.unpack("<I", self._exact(4))[0] != sum(payload) & 0xFFFFFFFF:
            raise IOError("checksum mismatch")
        return status, payload

    def _exact(self, n):
        data = self.ser.read(n)
        if len(data) != n:
            raise TimeoutError(f"short read: {len(data)} of {n} bytes")
        return data

    def info(self):
        status, p = self.command("i")
        return {"ack": status == 0, "id": p[:2].hex(), "maker": p[2:4].hex(),
                "failed_writes": p[4], "scl_idle": p[5], "sda_idle": p[6]}

    def probe(self):
        _, p = self.command("p")
        v = struct.unpack("<3I12I12I2I", p)
        samples, high_mask, low_mask = v[:3]
        edges, high = v[3:15], v[15:27]
        pins = {name: {"edges": edges[i], "high_pct": 100 * high[i] / samples,
                       "toggles": bool(high_mask >> i & 1 and low_mask >> i & 1)}
                for i, name in enumerate(PINS)}
        periods, hrefs = v[27:]
        return {"samples": samples, "pins": pins, "vsync_hz": edges[0] / 2 / 0.5,
                "lines_per_frame": hrefs / periods if periods else None}

    def pulls(self):
        """Per pin: 'floating', 'held low', 'held high' or 'active'."""
        up, down = struct.unpack("<2H", self.command("z")[1])
        names = PINS[:11] + ["SIOC", "SIOD"]
        kinds = {(1, 0): "floating", (0, 0): "held low", (1, 1): "held high", (0, 1): "active"}
        return {n: kinds[up >> i & 1, down >> i & 1] for i, n in enumerate(names)}

    def link_test(self):
        """Receive a synthetic frame and verify every byte."""
        data = self.command("t")[1]
        return data == bytes((i * 7 + (i >> 8)) & 0xFF for i in range(FRAME_BYTES))

    def power(self):
        """Percentage of time the test wire on PA0 reads high."""
        return self.command("v")[1][0]

    def stats(self, pol):
        """DCMI event counts over 1 s. pol: bit0 PCLK rising, bit1 VSYNC high, bit2 HREF high."""
        p = self.command("d", pol)[1]
        keys = ("lines", "vsyncs", "frames", "overruns", "errors", "bytes")
        v = struct.unpack("<6I300H", p)
        return dict(zip(keys, v[:6])), list(v[6:6 + min(v[0], 300)])

    def set_polarity(self, pol):
        self.command("P", pol)

    def set_xclk_speed(self, speed):
        self.command("x", speed)

    def frame(self):
        """Return (status, bytes captured by the board, pixel data)."""
        status, p = self.command("f")
        return status, struct.unpack("<I", p[:4])[0], p[4:]

    def read_reg(self, reg):
        status, p = self.command("r", reg)
        if status:
            raise IOError("camera did not acknowledge")
        return p[0]

    def write_reg(self, reg, val):
        if self.command("w", reg, val)[0]:
            raise IOError("camera did not acknowledge")


def to_image(data, swap=False):
    """RGB565, high byte first, to a PIL image. Short frames are padded black."""
    buf = data.ljust(FRAME_BYTES, b"\0")[:FRAME_BYTES]
    px = np.frombuffer(buf, "<u2" if swap else ">u2").reshape(HEIGHT, WIDTH)
    r, g, b = px >> 11, (px >> 5) & 0x3F, px & 0x1F
    rgb = np.dstack([(r << 3) | (r >> 2), (g << 2) | (g >> 4), (b << 3) | (b >> 2)])
    return Image.fromarray(rgb.astype(np.uint8), "RGB")


def main(argv):
    cam = Camera()
    cmd = argv[0] if argv else "id"
    if cmd == "id":
        print(cam.info())
    elif cmd == "init":
        print("status, failed writes:", cam.command("I"))
    elif cmd == "probe":
        r = cam.probe()
        for name, p in r["pins"].items():
            print(f"{name:6} edges={p['edges']:8d} high={p['high_pct']:5.1f}%")
        print({k: r[k] for k in ("samples", "vsync_hz", "lines_per_frame")})
    elif cmd == "pulls":
        for name, state in cam.pulls().items():
            print(f"{name:6} {state}")
    elif cmd == "link":
        start = time.time()
        good = sum(cam.link_test() for _ in range(40))
        print(f"{good}/40 frames intact, {40 / (time.time() - start):.1f} frames/s")
    elif cmd == "power":
        print(f"PA0 high {cam.power()}% of the time")
    elif cmd == "stats":
        for pol in range(8):
            counts, lengths = cam.stats(pol)
            common = collections.Counter(lengths).most_common(6)
            print(pol, counts, "line lengths:", common)
    elif cmd == "shot":
        status, total, data = cam.frame()
        print(f"{CAPTURE_STATUS[status]}: captured {total} bytes, expected {FRAME_BYTES}")
        to_image(data).save(argv[1])
    elif cmd == "reg":
        reg = int(argv[1], 0)
        if len(argv) > 2:
            cam.write_reg(reg, int(argv[2], 0))
        print(f"0x{reg:02x} = 0x{cam.read_reg(reg):02x}")
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main(sys.argv[1:])
