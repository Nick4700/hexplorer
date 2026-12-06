"""Laptop webcam as an MJPEG stream, in the same format as sim/test_cam.py (stand-in for the ESP32-CAM).

    python sim/webcam_cam.py [--device 0] [--port 8082] [--fps 15] [--size 320x240]

Serves http://127.0.0.1:8082/stream. Each frame carries X-Timestamp (wall clock when the frame left the camera
driver), so the dashboard's video panel shows resolution, fps and delay exactly as for the test stream.
Needs: pip install opencv-python
"""
import argparse
import http.server
import sys
import threading
import time

import cv2

BOUNDARY = "123456789000000000000987654321"
latest = {"jpg": None, "t": 0.0, "n": 0}
cond = threading.Condition()


def open_camera(device, w, h):
    # DirectShow opens webcams fast on Windows; elsewhere OpenCV picks the backend (AVFoundation on macOS)
    # macOS asks for camera permission on the first try and fails at once: keep trying while the dialog is open
    for attempt in range(30):
        cap = cv2.VideoCapture(device, cv2.CAP_DSHOW if sys.platform == "win32" else cv2.CAP_ANY)
        if cap.isOpened():
            break
        if attempt == 0:
            print("waiting for the camera (allow camera access if asked; macOS: System Settings > Privacy > Camera)")
        time.sleep(1)
    else:
        sys.exit(f"camera {device} could not be opened (in use, or no camera permission)")
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
    return cap


def capture(cap, w, h):
    n = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            continue
        t = time.time()                                   # time the frame reached this program
        frame = cv2.resize(frame, (w, h))
        stamp = time.strftime("%H:%M:%S", time.localtime(t)) + f".{int((t % 1) * 1000):03d}"
        cv2.putText(frame, f"WEBCAM {stamp} #{n}", (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (160, 255, 120), 1)
        jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()
        with cond:
            latest.update(jpg=jpg, t=t, n=n)
            cond.notify_all()
        n += 1


def handler_factory(fps):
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
            self.send_header("Access-Control-Allow-Origin", "*")      # the dashboard reads the stream with fetch
            self.send_header("Access-Control-Expose-Headers", "*")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            last, nxt = -1, time.monotonic()
            try:
                while True:
                    with cond:                                        # wait for a newer frame than the last sent
                        cond.wait_for(lambda: latest["n"] != last and latest["jpg"] is not None, timeout=2)
                        jpg, t, last = latest["jpg"], latest["t"], latest["n"]
                    self.wfile.write(f"--{BOUNDARY}\r\nContent-Type: image/jpeg\r\nContent-Length: {len(jpg)}\r\n"
                                     f"X-Timestamp: {t:.3f}\r\n\r\n".encode())
                    self.wfile.write(jpg)
                    self.wfile.write(b"\r\n")
                    self.wfile.flush()
                    nxt += 1.0 / fps
                    time.sleep(max(0.0, nxt - time.monotonic()))
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass
    return H


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--device", type=int, default=0)
    ap.add_argument("--port", type=int, default=8082)
    ap.add_argument("--fps", type=float, default=15)
    ap.add_argument("--size", default="320x240")
    a = ap.parse_args()
    w, h = map(int, a.size.lower().split("x"))
    cap = open_camera(a.device, w, h)
    threading.Thread(target=capture, args=(cap, w, h), daemon=True).start()
    srv = http.server.ThreadingHTTPServer(("127.0.0.1", a.port), handler_factory(a.fps))
    srv.daemon_threads = True
    print(f"webcam: http://127.0.0.1:{a.port}/stream  {w}x{h} at {a.fps} fps (Ctrl+C to stop)")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
