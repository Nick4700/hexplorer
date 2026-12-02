"""MJPEG test stream standing in for the ESP32-CAM (manual 12.2: "any MJPEG test stream").

    python sim/test_cam.py [--port 8081] [--fps 15] [--size 320x240]

Serves http://127.0.0.1:8081/stream as multipart/x-mixed-replace, the same format as the ESP32-CAM web server.
Each part carries an X-Timestamp header (wall clock, seconds) so the dashboard can measure the end-to-end delay;
the frame also shows the time, so the delay can be checked by eye. CORS is open so the page can read the stream.
"""
import argparse
import http.server
import io
import math
import threading
import time

from PIL import Image, ImageDraw

BOUNDARY = "123456789000000000000987654321"


def make_frame(w, h, t, n):
    img = Image.new("RGB", (w, h), (18, 22, 30))
    d = ImageDraw.Draw(img)
    # a floor grid moving towards the viewer, like walking forward
    horizon = h * 0.42
    off = (t * 0.6) % 1.0
    for i in range(12):
        z = (i + off) / 12.0
        y = horizon + (h - horizon) * z * z
        d.line([(0, y), (w, y)], fill=(40, 60, 80))
    for i in range(-8, 9):
        d.line([(w / 2, horizon), (w / 2 + i * w / 6, h)], fill=(40, 60, 80))
    # a marker-like square that drifts, so motion is obvious
    cx = w / 2 + math.sin(t * 0.8) * w * 0.25
    s = 34
    d.rectangle([cx - s / 2, horizon - s - 6, cx + s / 2, horizon - 6], fill=(240, 240, 240))
    d.rectangle([cx - s / 4, horizon - s * 0.75 - 6, cx + s / 4, horizon - s * 0.25 - 6], fill=(10, 10, 10))
    lt = time.localtime(t)
    stamp = time.strftime("%H:%M:%S", lt) + f".{int((t % 1) * 1000):03d}"
    d.rectangle([0, 0, w, 18], fill=(0, 0, 0))
    d.text((6, 3), f"TEST STREAM  {stamp}  #{n}", fill=(120, 255, 160))
    d.text((6, h - 14), f"{w}x{h}  (stand-in for ESP32-CAM)", fill=(150, 160, 175))
    buf = io.BytesIO()
    img.save(buf, "JPEG", quality=70)
    return buf.getvalue()


def handler_factory(w, h, fps):
    class H(http.server.BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            if not self.path.startswith("/stream"):
                self.send_response(200)
                self.send_header("Content-Type", "text/html")
                self.end_headers()
                self.wfile.write(b'<img src="/stream">')
                return
            self.send_response(200)
            self.send_header("Content-Type", f"multipart/x-mixed-replace;boundary={BOUNDARY}")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Expose-Headers", "*")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            n, nxt = 0, time.monotonic()
            try:
                while True:
                    t = time.time()
                    jpg = make_frame(w, h, t, n)
                    self.wfile.write(f"--{BOUNDARY}\r\nContent-Type: image/jpeg\r\nContent-Length: {len(jpg)}\r\n"
                                     f"X-Timestamp: {t:.3f}\r\n\r\n".encode())
                    self.wfile.write(jpg)
                    self.wfile.write(b"\r\n")
                    self.wfile.flush()
                    n += 1
                    nxt += 1.0 / fps
                    time.sleep(max(0.0, nxt - time.monotonic()))
            except (BrokenPipeError, ConnectionResetError):
                pass
    return H


def start(port=8081, w=320, h=240, fps=15, host="127.0.0.1"):
    srv = http.server.ThreadingHTTPServer((host, port), handler_factory(w, h, fps))
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8081)
    ap.add_argument("--fps", type=float, default=15)
    ap.add_argument("--size", default="320x240")
    a = ap.parse_args()
    w, h = map(int, a.size.lower().split("x"))
    start(a.port, w, h, a.fps)
    print(f"test camera: http://127.0.0.1:{a.port}/stream  {w}x{h} at {a.fps} fps")
    try:
        while True:
            time.sleep(3600)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
