#!/usr/bin/env python3
"""Live camera view at http://127.0.0.1:8000 (owns the serial port while running)."""
import io
import json
import queue
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from PIL import Image

from cam import CAPTURE_STATUS, FRAME_BYTES, Camera, to_image

PAGE = Path(__file__).with_name("index.html")
lock = threading.Lock()
state = {"message": "starting", "ok": False, "frame": 0, "fps": 0, "pins": None,
         "bars": False, "mirror": False, "flip": False, "swap": False}
png = b""
actions = queue.Queue()


def update(**values):
    with lock:
        state.update(values)


def apply_settings(cam):
    cam.write_reg(0x71, 0xB5 if state["bars"] else 0x35)
    cam.write_reg(0x1E, 0x07 | state["mirror"] << 5 | state["flip"] << 4)


def stream(cam):
    """Capture until the camera stops answering."""
    global png
    cam.command("I")
    apply_settings(cam)
    last = time.time()
    while True:
        while not actions.empty():
            name = actions.get()
            if name == "reinit":
                cam.command("I")
            else:
                update(**{name: not state[name]})
            apply_settings(cam)
        status, total, data = cam.frame()
        if not data:
            update(ok=False, message="camera answers on I2C but sends no pixels",
                   pins=cam.pulls())
            if not cam.info()["ack"]:
                return
            continue
        buf = io.BytesIO()
        image = to_image(data, state["swap"]).transpose(Image.Transpose.ROTATE_90)  # counterclockwise
        image.save(buf, "PNG", compress_level=1)
        now = time.time()
        good = status == 0 and total == FRAME_BYTES
        message = "live" if good else (
            f"{CAPTURE_STATUS[status]}: got {total} bytes, expected {FRAME_BYTES}")
        with lock:
            png = buf.getvalue()
            state.update(ok=good, message=message, pins=None, frame=state["frame"] + 1,
                         fps=round(1 / (now - last), 1))
        last = now


def worker():
    while True:
        cam = None
        try:
            cam = Camera()
            while True:
                if cam.info()["ack"]:
                    stream(cam)
                else:
                    pins = {"PA0 test wire": "powered" if cam.power() > 95 else "no voltage"}
                    pins.update(cam.pulls())
                    update(ok=False, fps=0, pins=pins,
                           message="board connected, camera not answering on I2C")
                    time.sleep(1)
        except Exception as error:
            update(ok=False, fps=0, pins=None, message=f"serial problem: {error}")
            time.sleep(1)
        finally:
            if cam:
                cam.ser.close()


class Handler(BaseHTTPRequestHandler):
    def reply(self, body, kind, code=200):
        self.send_response(code)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def local(self):
        # reject other hostnames, which blocks DNS rebinding
        return self.headers.get("Host", "").split(":")[0] in ("127.0.0.1", "localhost")

    def do_GET(self):
        path = urlparse(self.path).path
        if not self.local():
            self.reply(b"forbidden", "text/plain", 403)
        elif path == "/":
            self.reply(PAGE.read_bytes(), "text/html; charset=utf-8")
        elif path == "/status":
            with lock:
                self.reply(json.dumps(state).encode(), "application/json")
        elif path == "/frame.png" and png:
            self.reply(png, "image/png")
        else:
            self.reply(b"not found", "text/plain", 404)

    def do_POST(self):
        url = urlparse(self.path)
        name = parse_qs(url.query).get("name", [""])[0]
        # the custom header cannot be sent cross-site without a preflight
        if not self.local() or self.headers.get("X-Cam") != "1":
            self.reply(b"forbidden", "text/plain", 403)
        elif url.path == "/action" and name in ("bars", "mirror", "flip", "swap", "reinit"):
            if name == "swap":
                update(swap=not state["swap"])
            else:
                actions.put(name)
            self.reply(b"ok", "text/plain")
        else:
            self.reply(b"not found", "text/plain", 404)

    def log_message(self, *args):
        pass


if __name__ == "__main__":
    threading.Thread(target=worker, daemon=True).start()
    print("open http://127.0.0.1:8000")
    ThreadingHTTPServer(("127.0.0.1", 8000), Handler).serve_forever()
