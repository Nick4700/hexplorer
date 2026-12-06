"""M3 bench tests: Arduino Mega (1 x MPU6050 + 1 x VL53L0X) and ESP32-CAM, no hardware needed.

Run (from m3-demo/):  ./run_tests.sh
"""
import filecmp
import http.server
import math
import subprocess
import sys
import threading
import warnings
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
M3 = HERE.parent
ROOT = M3.parent
sys.path.insert(0, str(M3))
sys.path.insert(0, str(ROOT))
warnings.simplefilter("ignore", UserWarning)

import mega_bench as mb  # noqa: E402

SKETCH = M3 / "mega" / "mega_sensors"
STUBS = HERE / "arduino_stubs"
G = 9.80665


# ---------------------------------------------------------------- the Mega sketch

@pytest.mark.parametrize("std", ["c++17", "gnu++11"])
def test_mega_sketch_compiles_against_arduino_stubs(std):
    """Syntax and type check on the PC. gnu++11 is what the Arduino AVR core uses, so the shared header must also pass it."""
    r = subprocess.run(["g++", "-std=" + std, "-Wall", "-Wextra", "-Werror", "-fsyntax-only", "-x", "c++",
                        "-I", str(STUBS), "-I", str(SKETCH), str(SKETCH / "mega_sensors.ino")], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr


def test_mega_header_is_the_same_as_the_esp32_demo_header():
    """One conversion from raw counts to SI units, two copies (a sketch folder needs its own): they must not drift apart."""
    assert filecmp.cmp(SKETCH / "mpu6050_si.h", M3 / "esp32" / "imu_tilt" / "mpu6050_si.h", shallow=False)


def test_sketch_register_settings_match_the_header_scale_factors():
    """The header assumes accelerometer +-4 g (0x08 -> 8192 LSB/g) and gyro +-500 dps (0x08 -> 65.5 LSB/dps)."""
    text = (SKETCH / "mega_sensors.ino").read_text(encoding="utf-8")
    assert "write_reg(0x1C, 0x08)" in text and "write_reg(0x1B, 0x08)" in text
    header = (SKETCH / "mpu6050_si.h").read_text(encoding="utf-8")
    assert "kAccelLsbPerG = 8192.0f" in header and "kGyroLsbPerDps = 65.5f" in header


# ---------------------------------------------------------------- the line format

def line(t_ms, tof=500, a=(0.0, 0.0, G), g=(0.0, 0.0, 0.0)):
    return "t_ms:%d,tof_mm:%d,ax:%.3f,ay:%.3f,az:%.3f,gx:%.4f,gy:%.4f,gz:%.4f" % (t_ms, tof, *a, *g)


def test_parse_line_reads_what_the_sketch_prints():
    s = mb.parse_line("t_ms:12345,tof_mm:312,ax:0.12,ay:-0.03,az:9.81,gx:0.001,gy:0.000,gz:-0.002\r\n")
    assert s == {"t_s": 12.345, "tof_mm": 312, "accel": [0.12, -0.03, 9.81], "gyro": [0.001, 0.0, -0.002]}


@pytest.mark.parametrize("bad", ["", "# ready", "# ERROR: VL53L0X not found", "garbage", "t_ms:1,tof_mm:2",
                                 "t_ms:1,tof_mm:x,ax:0,ay:0,az:9,gx:0,gy:0,gz:0",
                                 "t_ms:1,tof_mm:2,ax:nan,ay:0,az:9,gx:0,gy:0,gz:0"])
def test_parse_line_drops_comments_and_broken_lines(bad):
    assert mb.parse_line(bad) is None


def test_the_sketch_output_format_is_what_the_parser_expects():
    """The key names in the .ino and in the parser are the same (a rename on one side would silently break the link)."""
    text = (SKETCH / "mega_sensors.ino").read_text(encoding="utf-8")
    for key in ("t_ms:", "tof_mm:", "ax:", "ay:", "az:", "gx:", "gy:", "gz:"):
        assert 'print("%s")' % key in text or 'print(",%s")' % key in text, key


# ---------------------------------------------------------------- M3 on one ToF and one IMU

def feed(bench, n, t0, tof=500, a=(0.0, 0.0, G), g=(0.0, 0.0, 0.0), dt_ms=50):
    res = None
    for i in range(n):
        res = bench.update(mb.parse_line(line(t0 + i * dt_ms, tof, a, g))) or res
    return res, t0 + n * dt_ms


def test_flat_and_still_reads_zero_tilt():
    res, _ = feed(mb.Bench(), 40, 0)
    assert abs(res["roll_deg"]) < 0.1 and abs(res["pitch_deg"]) < 0.1 and not res["upside_down"]


def test_tilt_from_gravity_roll_and_pitch_signs():
    roll = math.radians(30)
    res, _ = feed(mb.Bench(), 80, 0, a=(0.0, G * math.sin(roll), G * math.cos(roll)))
    assert res["roll_deg"] == pytest.approx(30.0, abs=1.0)                       # roll + = right side down
    pitch = math.radians(20)
    res, _ = feed(mb.Bench(), 80, 0, a=(-G * math.sin(pitch), 0.0, G * math.cos(pitch)))
    assert res["pitch_deg"] == pytest.approx(20.0, abs=1.0)                      # pitch + = nose down


def test_flipping_over_with_the_gyro_sets_and_clears_the_upside_down_flag():
    b = mb.Bench()
    _, t = feed(b, 40, 0)
    roll, seen_flip = 0.0, False
    for _ in range(20):                                   # 1 s at 180 deg/s, 20 Hz
        roll += math.pi / 20
        res = b.update(mb.parse_line(line(t, a=(0.0, G * math.sin(roll), G * math.cos(roll)), g=(math.pi, 0.0, 0.0))))
        t += 50
        seen_flip |= bool(res and res["upside_down"])
    assert seen_flip and res["upside_down"] and res["ahead"].startswith("unknown")
    for _ in range(20):                                   # and back
        roll -= math.pi / 20
        res = b.update(mb.parse_line(line(t, a=(0.0, G * math.sin(roll), G * math.cos(roll)), g=(-math.pi, 0.0, 0.0))))
        t += 50
    res, _ = feed(b, 40, t)
    assert not res["upside_down"] and abs(res["roll_deg"]) < 3


def test_obstacle_closer_than_L_is_go_around_with_the_distance():
    res, _ = feed(mb.Bench(), 30, 0, tof=150)
    assert res["ahead"] == "obstacle (go_around)" and res["distance_m"] == pytest.approx(0.150, abs=1e-6)


@pytest.mark.parametrize("tof", [500, 1200, 3000])
def test_nothing_within_L_is_clear_to_L_not_a_claim_of_a_free_floor(tof):
    res, _ = feed(mb.Bench(), 30, 0, tof=tof)
    assert res["ahead"].startswith("clear to 0.20 m") and res["distance_m"] is None


def test_no_reading_is_reported_as_no_reading():
    res, _ = feed(mb.Bench(), 30, 0, tof=0)
    assert res["ahead"] == "no reading"


def test_obstacle_is_judged_on_the_median_of_three_readings():
    """M3 needs 3 readings before it trusts a slot, and one wrong reading in a row does not move the median."""
    b = mb.Bench()
    _, t = feed(b, 20, 0, tof=500)
    res, t = feed(b, 1, t, tof=100)                       # a single glitch
    assert res["ahead"].startswith("clear")
    res, t = feed(b, 3, t, tof=100)
    assert res["ahead"] == "obstacle (go_around)"


def test_a_gap_or_a_reset_of_the_mega_restarts_the_filter_instead_of_integrating_a_huge_dt():
    b = mb.Bench()
    _, t = feed(b, 30, 10_000)
    assert b.update(mb.parse_line(line(t + 2000))) is None        # 2 s of silence
    assert b.update(mb.parse_line(line(5))) is None               # the Mega restarted: the clock went back
    res, _ = feed(b, 30, 100)
    assert res is not None and abs(res["roll_deg"]) < 0.5


def test_the_stdin_path_prints_a_status_line_per_sample():
    text = "\n".join(["# ready"] + [line(i * 50, 150) for i in range(30)]) + "\n"
    r = subprocess.run([sys.executable, "-W", "ignore", str(M3 / "mega_bench.py"), "--source", "stdin", "--rate", "0"],
                       input=text, capture_output=True, text=True, timeout=60)
    assert r.returncode == 0, r.stderr
    rows = r.stdout.strip().splitlines()
    assert len(rows) >= 20 and all("upright" in x for x in rows)
    assert "obstacle (go_around) at 0.150 m" in rows[-1] and "(tof 150 mm)" in rows[-1]


def test_the_sim_source_makes_lines_the_parser_accepts():
    lines = list(mb.sim_lines(seconds=0.4))
    assert len(lines) >= 5 and all(mb.parse_line(x) for x in lines)


# ---------------------------------------------------------------- the camera

def marker_frame(side_px=80, centre=(160, 120)):
    """A 320 x 240 picture (the ESP32-CAM QVGA size) with ArUco id 7 of the given size at the given centre."""
    import cv2
    import numpy as np
    img = np.full((240, 320, 3), 255, dtype=np.uint8)
    m = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), 7, side_px)
    x0, y0 = centre[0] - side_px // 2, centre[1] - side_px // 2
    img[y0:y0 + side_px, x0:x0 + side_px] = cv2.cvtColor(m, cv2.COLOR_GRAY2BGR)
    return img


def test_goal_marker_in_a_320x240_frame_is_found_ahead_of_the_camera():
    """Hand check: depth = f * side / pixels = 300 * 0.08 / 80 = 0.30 m, plus the camera 0.084 m ahead of the body centre."""
    b = mb.Bench(enable_vision=True)
    m = b.pipe.detect_marker(frame=marker_frame())
    assert m["id"] == 7
    assert m["position_body_m"][0] == pytest.approx(0.30 + 0.084, abs=0.01)
    assert abs(m["bearing_rad"]) < math.radians(1.0)


def test_marker_to_the_left_gives_a_positive_bearing():
    b = mb.Bench(enable_vision=True)
    m = b.pipe.detect_marker(frame=marker_frame(centre=(80, 120)))            # left half of the picture
    assert m is not None and m["bearing_rad"] > math.radians(5)


def test_no_marker_in_an_empty_frame():
    import numpy as np
    b = mb.Bench(enable_vision=True)
    assert b.pipe.detect_marker(frame=np.full((240, 320, 3), 255, dtype=np.uint8)) is None


def test_marker_result_is_added_to_the_status_line():
    b = mb.Bench(enable_vision=True)
    b.marker = b.pipe.detect_marker(frame=marker_frame())
    res, _ = feed(b, 30, 0)
    assert "marker 7: bearing" in mb.describe(res, 500)


def test_a_snapshot_over_http_is_decoded_like_the_esp32_cam_would_send_it():
    """A local web server plays the camera: GET /capture returns a JPEG. fetch_frame + the marker finder see marker 7."""
    import cv2
    ok, jpg = cv2.imencode(".jpg", marker_frame(), [cv2.IMWRITE_JPEG_QUALITY, 80])
    assert ok

    class Cam(http.server.BaseHTTPRequestHandler):
        def do_GET(self):
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(jpg)))
            self.end_headers()
            self.wfile.write(jpg.tobytes())

        def log_message(self, *args):
            pass

    srv = http.server.HTTPServer(("127.0.0.1", 0), Cam)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    try:
        frame = mb.fetch_frame("http://127.0.0.1:%d/capture" % srv.server_port)
        assert frame.shape == (240, 320, 3)
        assert mb.Bench(enable_vision=True).pipe.detect_marker(frame=frame)["id"] == 7
    finally:
        srv.shutdown()


def test_camera_sketch_uses_the_frame_size_of_the_marker_config():
    """FRAMESIZE_QVGA is 320 x 240 = goal_marker.image_size_px. Not compiled here (needs the ESP32 board package)."""
    text = (M3 / "esp32" / "cam_snapshot" / "cam_snapshot.ino").read_text(encoding="utf-8")
    assert "FRAMESIZE_QVGA" in text and '"/capture"' in text
    assert mb.bench_config()["goal_marker"]["image_size_px"] == [320, 240]
