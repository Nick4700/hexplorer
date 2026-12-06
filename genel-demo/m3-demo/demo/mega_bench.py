"""M3 bench demo: Arduino Mega (1 x MPU6050 + 1 x VL53L0X) and an ESP32-CAM, through M3's own perception code.

    python mega_bench.py --port /dev/ttyACM0                        # Mega on a serial port (Windows: --port COM5)
    python mega_bench.py --port /dev/ttyACM0 --cam http://192.168.1.50/capture    # plus the camera
    python mega_bench.py --source sim                               # no hardware: a made-up tilting, approaching bench
    python mega_bench.py --source stdin < lines.txt                 # lines from anywhere

The Mega (mega_sensors.ino) prints   t_ms:..,tof_mm:..,ax:..,ay:..,az:..,gx:..,gy:..,gz:..   about 20 times a second.
Nothing is re-implemented here: M3's PerceptionPipeline does the work (laptop/perception).
  * tilt and upside-down: OrientationEstimator from the accelerometer and gyro (the same algorithm as the firmware header)
  * what is ahead: Terrain from ONE sensor, placed in slot 1 (front_low, the low forward beam) of the real robot's geometry.yaml
  * goal marker: GoalMarker on a camera frame (ArUco id 7, 320 x 240), if --cam or --image is given

What one ToF can and cannot say (the full robot has seven):
  * obstacle ahead (closer than L = the body length): M3 says "go_around" and the distance.
  * nothing closer than L: this script prints "clear to L", NOT M3's "clear": M3 calls it clear only when the two flat beams
    and the angled beam agree. One beam cannot tell a free floor from a ledge, a low step or a wall far away.
  * no wall angle (that needs two side sensors), no step height or ledge (that needs the angled beam).
Mount the MPU6050 flat, chip up, X forward, Y left (README). Keep it still for 2 seconds after reset (gyro zero point).
"""
import argparse
import math
import sys
import threading
import time
import warnings
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))

from laptop.perception.config import load_config  # noqa: E402
from laptop.perception.pipeline import PerceptionPipeline  # noqa: E402

TOF_SLOT = 1                 # front_low: the low beam that looks straight ahead
MAX_RANGE_MM = 1200          # VL53L0X default mode (geometry.yaml: range_m)
MAX_DT_S = 0.25              # the orientation filter rejects a longer gap; so do we, then it starts again


def bench_config():
    """The real robot's geometry.yaml with M3's overrides (config/perception.yaml). Same file the full system reads."""
    return load_config(ROOT / "geometry" / "geometry.yaml", ROOT / "config" / "perception.yaml")


def to_m(mm):
    """Mega's mm -> what M3 expects: metres if valid, 'out_of_range' if the sensor saw nothing, None if no reading."""
    if mm is None or mm <= 0:
        return None
    if mm >= MAX_RANGE_MM:
        return "out_of_range"
    return mm / 1000.0


def parse_line(line):
    """'t_ms:5,tof_mm:312,ax:..' -> dict(t_s, tof_mm, accel, gyro). Comments (#...) and broken lines -> None."""
    line = line.strip()
    if not line or line.startswith("#"):
        return None
    try:
        f = dict(part.split(":") for part in line.split(","))
        vals = [float(f[k]) for k in ("ax", "ay", "az", "gx", "gy", "gz")]
        out = {"t_s": int(f["t_ms"]) / 1000.0, "tof_mm": int(f["tof_mm"]), "accel": vals[:3], "gyro": vals[3:]}
    except (ValueError, KeyError):
        return None
    if not all(math.isfinite(v) for v in vals):
        return None
    return out


class Bench:
    """Turns Mega samples (and camera frames) into one status dict per sample."""

    def __init__(self, enable_vision=False):
        self.cfg = bench_config()
        self.pipe = PerceptionPipeline(self.cfg, enable_vision=enable_vision)
        self.L = self.cfg["L_m"]
        self.last_t = None
        self.marker = None                      # newest marker result (set by the camera thread / --image)

    def update(self, sample):
        """-> dict(roll_deg, pitch_deg, upside_down, ahead, distance_m, marker) or None while the filter starts."""
        t = sample["t_s"]
        dt, self.last_t = (None if self.last_t is None else t - self.last_t), t
        if dt is None:
            return None
        if dt <= 0 or dt > MAX_DT_S:                       # a reset of the Mega or a long gap
            self.pipe.reset()
            return None
        tof = [None] * 7
        tof[TOF_SLOT] = to_m(sample["tof_mm"])
        packet = self.pipe.step(tof, imu={"accel": sample["accel"], "gyro": sample["gyro"], "dt": dt}, marker=self.marker)
        data = packet["data"]
        att = data["orientation"]
        if att is None:
            return None
        ahead = data["ahead"]
        if att["upside_down"]:
            kind, dist = "unknown (upside down)", None
        elif ahead["kind"] == "go_around":
            kind, dist = "obstacle (go_around)", ahead["distance_m"]
        elif tof[TOF_SLOT] is None:
            kind, dist = "no reading", None
        else:
            kind, dist = "clear to %.2f m" % self.L, None
        return {"roll_deg": math.degrees(att["roll_rad"]), "pitch_deg": math.degrees(att["pitch_rad"]),
                "upside_down": att["upside_down"], "ahead": kind, "distance_m": dist, "marker": data["marker"]}


def describe(res, raw_tof_mm):
    s = "roll %+6.1f  pitch %+6.1f  %-9s| ahead: %s" % (
        res["roll_deg"], res["pitch_deg"], "UPSIDE-DOWN" if res["upside_down"] else "upright", res["ahead"])
    if res["distance_m"] is not None:
        s += " at %.3f m" % res["distance_m"]
    s += "  (tof %d mm)" % raw_tof_mm
    m = res["marker"]
    if m is not None:
        s += "  | marker %d: bearing %+.1f deg, range %.2f m" % (m["id"], math.degrees(m["bearing_rad"]), m["range_m"])
    return s


# --------------------------------------------------------------------------- camera

def decode_jpeg(data):
    import cv2
    import numpy as np
    return cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)


def fetch_frame(url, timeout=2.0):
    from urllib.request import urlopen
    with urlopen(url, timeout=timeout) as r:
        return decode_jpeg(r.read())


def camera_thread(bench, url, period_s, stop):
    """Asks the ESP32-CAM for a picture every period_s seconds; keeps the newest marker result in bench.marker."""
    while not stop.is_set():
        try:
            frame = fetch_frame(url)
            if frame is None:
                raise ValueError("not a JPEG")
            bench.marker = bench.pipe.detect_marker(frame=frame)
        except Exception as e:                 # network down, wrong size, ... : say it once per failure, keep running
            bench.marker = None
            print("# camera: %s" % e, file=sys.stderr, flush=True)
        stop.wait(period_s)


# --------------------------------------------------------------------------- inputs

def sim_lines(seconds=None):
    """No hardware: the board sways +-25 deg in roll, a wall comes closer and goes away again, 3 mm noise, 20 lines/s."""
    import random
    rng = random.Random(1)
    t0 = time.monotonic()
    prev_roll, prev_t = 0.0, 0.0
    while seconds is None or time.monotonic() - t0 < seconds:
        t = time.monotonic() - t0
        roll = math.radians(25) * math.sin(t * 0.7)
        gx = (roll - prev_roll) / (t - prev_t) if t > prev_t else 0.0
        prev_roll, prev_t = roll, t
        dist_mm = 600 + 450 * math.sin(t * 0.5) + rng.gauss(0, 3)
        ay, az = 9.81 * math.sin(roll), 9.81 * math.cos(roll)
        yield "t_ms:%d,tof_mm:%d,ax:0.000,ay:%.3f,az:%.3f,gx:%.4f,gy:0.0000,gz:0.0000" % (
            round(t * 1000), round(dist_mm), ay, az, gx)
        time.sleep(0.05)


def serial_lines(port, baud):
    import serial   # pyserial
    with serial.Serial(port, baud, timeout=1) as ser:
        while True:
            raw = ser.readline()
            if raw:
                yield raw.decode("utf-8", "replace")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", choices=["serial", "stdin", "sim"], default=None)
    ap.add_argument("--port", help="Mega's serial port, e.g. /dev/ttyACM0 or COM5 (given: --source serial)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--cam", help="ESP32-CAM snapshot URL, e.g. http://192.168.1.50/capture")
    ap.add_argument("--cam-period", type=float, default=0.5, help="seconds between camera pictures")
    ap.add_argument("--image", help="a picture file instead of the camera (finds the goal marker once)")
    ap.add_argument("--rate", type=float, default=5.0, help="lines on the screen per second at most (0 = all)")
    a = ap.parse_args()
    source = a.source or ("serial" if a.port else "sim")
    if source == "serial" and not a.port:
        ap.error("--source serial needs --port")
    warnings.simplefilter("ignore", UserWarning)
    bench = Bench(enable_vision=bool(a.cam or a.image))
    stop = threading.Event()
    if a.image:
        bench.marker = bench.pipe.detect_marker(image_path=a.image)
    if a.cam:
        threading.Thread(target=camera_thread, args=(bench, a.cam, a.cam_period, stop), daemon=True).start()
    lines = (serial_lines(a.port, a.baud) if source == "serial" else sim_lines() if source == "sim" else sys.stdin)
    print("# source: %s. Stop with Ctrl+C" % source, file=sys.stderr)
    last = 0.0
    try:
        for line in lines:
            sample = parse_line(line)
            if sample is None:
                continue
            res = bench.update(sample)
            now = time.monotonic()
            if res is None or (a.rate > 0 and now - last < 1.0 / a.rate):
                continue
            last = now
            print(describe(res, sample["tof_mm"]), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()


if __name__ == "__main__":
    main()
