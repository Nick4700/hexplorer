"""M3 demo testleri (donanimsiz): sketch'ler, ham sayidan aciya zincir, iki sensorlu duvar, kopru uzerinden M3.

Calistir:  python genel_demo.py test-m3
"""
import asyncio
import filecmp
import json
import math
import subprocess
import sys
import time
import warnings
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
M3 = HERE.parent
ROOT = M3.parent
sys.path.insert(0, str(M3))
sys.path.insert(0, str(ROOT))
warnings.simplefilter("ignore", UserWarning)

import two_tof_wall as ttw  # noqa: E402

IMU = M3 / "esp32" / "imu_tilt"
STUBS = HERE / "arduino_stubs"


# ---------------------------------------------------------------- ESP32 sketch'leri

def test_sketch_header_is_the_m3_header():
    """Sketch'in yanindaki orientation.h, M3'un (PR #2) firmware basligiyla bayt bayt ayni: iki kopya ayrismasin."""
    assert filecmp.cmp(IMU / "orientation.h", ROOT / "firmware" / "src" / "estimation" / "orientation.h", shallow=False)


@pytest.mark.parametrize("sketch", ["imu_tilt/imu_tilt.ino", "two_tof_wall/two_tof_wall.ino"])
def test_sketches_compile_against_arduino_stubs(sketch):
    """Gercek ESP32'ye yuklemeden once soz dizimi ve tur denetimi (Arduino/Wire/VL53L0X imzalari taklit edilir)."""
    path = M3 / "esp32" / sketch
    r = subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-fsyntax-only", "-x", "c++",
                        "-I", str(STUBS), "-I", str(path.parent), str(path)], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr


HARNESS = r"""
#include "orientation.h"
#include "mpu6050_si.h"
#include <cmath>
#include <cstdio>
using namespace hexplorer;

// Sketch'in yaptigi zincir: ham sayi -> to_si -> Orientation::update. Gercek donusu taklit eder:
// gercek aci phi (x etrafinda), up_govde = (0, sin phi, cos phi); jiroskop x = d(phi)/dt.
static RawSample sample(double roll, double pitch, double gx_rads, int gbias) {
    double up[3] = {-std::sin(pitch), std::cos(pitch) * std::sin(roll), std::cos(pitch) * std::cos(roll)};
    RawSample s;
    s.ax = (int16_t)std::lround(up[0] * kAccelLsbPerG);
    s.ay = (int16_t)std::lround(up[1] * kAccelLsbPerG);
    s.az = (int16_t)std::lround(up[2] * kAccelLsbPerG);
    s.gx = (int16_t)std::lround(gx_rads / kDegToRad * kGyroLsbPerDps) + gbias;
    s.gy = gbias; s.gz = -gbias;
    return s;
}

int main() {
    const int GBIAS = 25;            // ~0.4 derece/s jiroskop sifir kaymasi: gercek MPU6050'de normal
    const double DT = 0.01;
    Orientation f; Biases b; Attitude att{};
    // 1) durgun kalibrasyon (sketch'teki calibrate_gyro)
    double sx = 0, sy = 0, sz = 0; int n = 200;
    for (int i = 0; i < n; ++i) { RawSample s = sample(0, 0, 0, GBIAS); sx += s.gx; sy += s.gy; sz += s.gz; }
    b.gx = sx / n; b.gy = sy / n; b.gz = sz / n;
    double t = 0, roll = 0, pitch = 0;
    auto step = [&](double gx_rads, const char* phase) {
        RawSample s = sample(roll, pitch, gx_rads, GBIAS);
        float a[3], g[3]; to_si(s, b, a, g);
        if (f.update({a[0], a[1], a[2]}, {g[0], g[1], g[2]}, DT, att))
            std::printf("%s %.2f %.2f %.2f %d\n", phase, t, att.roll_rad * 57.29578, att.pitch_rad * 57.29578, att.upside_down ? 1 : 0);
        t += DT;
    };
    for (int i = 0; i < 200; ++i) step(0, "level");                                 // 2 s dik
    pitch = 30 * M_PI / 180;
    for (int i = 0; i < 300; ++i) step(0, "pitch30");                               // 3 s burun 30 derece asagi
    pitch = 0;
    for (int i = 0; i < 200; ++i) step(0, "level2");
    for (int i = 0; i < 100; ++i) { roll += M_PI * DT; step(M_PI, "flipping"); }    // 1 s'de 180 derece (180 dps)
    for (int i = 0; i < 200; ++i) step(0, "flipped");                               // 2 s ters
    for (int i = 0; i < 100; ++i) { roll -= M_PI * DT; step(-M_PI, "back"); }
    for (int i = 0; i < 200; ++i) step(0, "upright");
    return 0;
}
"""


def run_harness(tmp_path):
    src = tmp_path / "harness.cpp"
    src.write_text(HARNESS)
    exe = tmp_path / "harness"
    r = subprocess.run(["g++", "-std=c++17", "-O1", "-I", str(IMU), str(src), "-o", str(exe)],
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    rows = {}
    for line in subprocess.run([str(exe)], capture_output=True, text=True, check=True).stdout.splitlines():
        phase, t, roll, pitch, flipped = line.split()
        rows.setdefault(phase, []).append((float(t), float(roll), float(pitch), int(flipped)))
    return rows


def test_raw_counts_to_tilt_and_flip_chain(tmp_path):
    """MPU6050 ham sayilari (gyro kaymasi dahil) -> to_si -> Orientation: duz, 30 derece egim, ters, geri."""
    rows = run_harness(tmp_path)
    for t, roll, pitch, flipped in rows["level"][-50:]:
        assert abs(roll) < 0.5 and abs(pitch) < 0.5 and flipped == 0, (t, roll, pitch)
    end = rows["pitch30"][-1]
    assert abs(end[2] - 30.0) < 1.0 and end[3] == 0, end                 # pitch + = burun asagi
    assert abs(rows["level2"][-1][2]) < 1.0
    assert any(r[3] == 1 for r in rows["flipping"]), "donerken bayrak acilmali (~120 derece)"
    for t, roll, pitch, flipped in rows["flipped"][-50:]:
        assert flipped == 1 and abs(abs(roll) - 180.0) < 3.0, (t, roll, flipped)
    assert any(r[3] == 0 for r in rows["back"]), "geri donerken bayrak kapanmali (~100 derece: histerezis)"
    for t, roll, pitch, flipped in rows["upright"][-50:]:
        assert flipped == 0 and abs(roll) < 3.0, (t, roll, flipped)


def test_flag_has_hysteresis(tmp_path):
    """Bayrak ~120 derecede acilir, ~100'de kapanir: arada titreme yok."""
    rows = run_harness(tmp_path)
    up = [r for r in rows["flipping"]]
    on = next(r for r in up if r[3] == 1)
    assert 110 < abs(on[1]) < 135, on
    down = [r for r in rows["back"]]
    off = next(r for r in down if r[3] == 0)
    assert 80 < abs(off[1]) < 112, off


# ---------------------------------------------------------------- iki sensorlu duvar (demo 3)

@pytest.mark.parametrize("baseline", [0.05, 0.10, 0.20])
@pytest.mark.parametrize("dist", [0.10, 0.30, 0.80])
@pytest.mark.parametrize("angle", [-30, -15, 0, 5, 10, 20, 30])
def test_wall_distance_and_angle_exact(baseline, dist, angle):
    th = math.radians(angle)
    front = (dist + baseline / 2 * math.tan(th)) * 1000
    rear = (dist - baseline / 2 * math.tan(th)) * 1000
    if rear < 30 or front >= ttw.MAX_RANGE_MM:
        pytest.skip("sensor menzili disinda")
    res = ttw.WallMeter(baseline).update(round(front, 3), round(rear, 3))
    assert res["angle_deg"] == pytest.approx(angle, abs=0.01)
    assert res["distance_m"] == pytest.approx(dist * math.cos(th), abs=1e-4)


def test_wall_invalid_and_out_of_range_give_none():
    m = ttw.WallMeter(0.10)
    assert m.update(0, 300) is None            # zaman asimi
    assert m.update(300, 2000) is None         # menzil disi
    assert m.update(300, 300)["angle_deg"] == pytest.approx(0.0)   # gecerli okuma yine sonuc verir


def test_wall_error_budget_matches_the_docstring():
    """3 mm'lik tek sensor hatasi 10 cm aralikta yaklasik 1.7 derece (iki_tof_wall.py aciklamasi)."""
    res = ttw.WallMeter(0.10).update(303, 300)
    assert res["angle_deg"] == pytest.approx(math.degrees(math.atan(0.003 / 0.10)), abs=0.01)
    assert 1.6 < res["angle_deg"] < 1.8


def test_parse_line_handles_plotter_format_and_garbage():
    assert ttw.parse_line("front_mm:304,rear_mm:296\n") == (304, 296)
    assert ttw.parse_line("# hazir") is None and ttw.parse_line("") is None
    assert ttw.parse_line("front_mm:abc,rear_mm:1") is None and ttw.parse_line("rastgele") is None


def test_baseline_is_validated():
    with pytest.raises(ValueError):
        ttw.WallMeter(0.0)
    with pytest.raises(ValueError):
        ttw.WallMeter(5.0)


# ---------------------------------------------------------------- M5 koprusu uzerinden M3

M5 = ROOT / "m5-demo"
for p in (M5, M5 / "sim"):
    sys.path.insert(0, str(p))
import os  # noqa: E402

os.environ.setdefault("HEX_M4_DIR", str(ROOT.parent))
websockets = pytest.importorskip("websockets")
from websockets.asyncio.client import connect  # noqa: E402

import bridge as bridge_mod  # noqa: E402
import virtual_robot as vr  # noqa: E402
import m3_bridge  # noqa: E402

if vr.find_m4_dir() is None:
    pytest.skip("m4-demo bulunamadi", allow_module_level=True)


class Sys:
    """bridge <-UDP-> kinematik sanal robot, WebSocket'te M3 istemcisi + bir test istemcisi."""

    async def __aenter__(self):
        self.bridge, self.bt, self.server, self.btask = await bridge_mod.start(
            robot_port=9, telemetry_port=0, ws_port=0, udp_host="127.0.0.1", record_dir=None)
        tport = self.bt.get_extra_info("sockname")[1]
        self.robot, self.rt, self.rtask = await vr.serve("kinematic", host="127.0.0.1", port=0,
                                                         telemetry_port=tport, boot_s=0.2)
        self.bridge.robot = ("127.0.0.1", self.rt.get_extra_info("sockname")[1])
        self.url = "ws://127.0.0.1:%d" % list(self.server.sockets)[0].getsockname()[1]
        self.stop = asyncio.Event()
        self.m3 = asyncio.create_task(m3_bridge.run(self.url, m3_bridge.make_pipeline(), self.stop))
        self.ws = await connect(self.url)
        self.last = {}
        self.reader = asyncio.create_task(self._read())
        return self

    async def _read(self):
        async for raw in self.ws:
            m = json.loads(raw)
            self.last[m["topic"]] = m["data"]

    async def wait_for(self, pred, timeout=8.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            p = self.last.get("perception")
            if p and pred(p):
                return p
            await asyncio.sleep(0.05)
        raise AssertionError("beklenen perception gelmedi; son: %r" % self.last.get("perception"))

    async def __aexit__(self, *exc):
        self.stop.set()
        for t in (self.m3, self.reader, self.btask, self.rtask):
            t.cancel()
        await self.ws.close()
        self.server.close()
        self.bt.close()
        self.rt.close()


def run(coro):
    return asyncio.run(asyncio.wait_for(coro, 40))


def test_m3_reads_m5_telemetry_walls_and_clear_floor():
    """M5'in gercek telemetri semasi (tof_mm, roll, pitch, 0/1) M3'a ulasir; sol/sag duvar arena ile ayni.
    Robot arenada (-0.4, -0.3), yaw 0: sol duvar y=0.6 -> 0.90 m, sag duvar y=-0.6 -> 0.30 m."""
    async def go():
        async with Sys() as s:
            p = await s.wait_for(lambda p: p["walls"]["left"] and p["walls"]["right"])
            assert p["walls"]["left"]["distance_m"] == pytest.approx(0.90, abs=0.03)
            assert p["walls"]["right"]["distance_m"] == pytest.approx(0.30, abs=0.03)
            assert abs(math.degrees(p["walls"]["left"]["angle_rad"])) < 4
            assert p["orientation"]["upside_down"] is False
    run(go())


def test_m3_floor_is_clear_at_the_m5_default_stance_and_at_m4_stance():
    """M5'in varsayilan durusu (sifir poz) ve M4'un 45 mm durusu: ikisinde de duz zemin 'clear' (ucurum degil)."""
    async def go():
        async with Sys() as s:
            p = await s.wait_for(lambda p: p["ahead"]["kind"] != "unknown")
            assert p["ahead"]["kind"] == "clear", p["ahead"]
            await s.ws.send(json.dumps({"topic": "params", "data": {"body_height": -0.0088}}))
            await asyncio.sleep(2.0)
            p = await s.wait_for(lambda p: p["ahead"]["kind"] != "unknown")
            assert p["ahead"]["kind"] == "clear", p["ahead"]
    run(go())


def test_without_stance_compensation_flat_floor_looks_like_a_ledge():
    """Kontrol: duzeltme olmadan (PR #2'nin kendi akisi) varsayilan durusta duz zemin 'ucurum' gorunur."""
    async def go():
        async with Sys() as s:
            await s.wait_for(lambda p: p["ahead"]["kind"] != "unknown")
            pipe = m3_bridge.make_pipeline()
            kinds = set()
            for _ in range(5):
                tel = {"topic": "telemetry", "data": dict(s.last["telemetry"])}
                kinds.add(pipe.process_packet(tel)["data"]["ahead"]["kind"])
                await asyncio.sleep(0.1)
            assert kinds == {"ledge_candidate"}, kinds
    run(go())


def test_m3_goes_unknown_when_telemetry_stops():
    """Telemetri 1 s susarsa M3 'unknown' yayinlar (M3 karari, PR #2 ile ayni davranis)."""
    async def go():
        async with Sys() as s:
            await s.wait_for(lambda p: p["ahead"]["kind"] == "clear")
            s.rtask.cancel()
            s.rt.close()
            await s.wait_for(lambda p: p["ahead"]["kind"] == "unknown", timeout=5)
    run(go())
