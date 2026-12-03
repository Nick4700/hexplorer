"""Regression tests for the M3 bugs found by the tester (see STUDY.md part C). No hardware, no other module.

Bug 1  bridge mode answers `unknown` to every real robot packet (protocol.h field names)
Bug 2  an unclimbable step looks `climb_candidate` while the robot approaches it
Bug 3  low steps are invisible to the beams (M1 puts front_low at 44.6 mm)
Bug 4  a far, tiny ArUco marker gives a wrong position
Bug 5  M3's climb limit (0.3 x H with M3's H) is larger than what the robot can climb
Weak   filter warm-up, wall angle smoothing, H must not change with the stance, C++ parity test must run

The approach simulator ray-casts the three front beams against a step, with M1's real sensor positions.
Run (from m3-demo/):  ./run_tests.sh
"""
import asyncio
import copy
import json
import math
import random
import sys
import time
import warnings
from pathlib import Path

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
M3 = HERE.parents[1]
sys.path.insert(0, str(M3 / "demo"))
sys.path.insert(0, str(M3))
warnings.simplefilter("ignore", UserWarning)

import m3_bridge  # noqa: E402
from laptop.perception.terrain import Terrain  # noqa: E402

FAR = "out_of_range"
MM = 0.001
CONFIG = m3_bridge.make_pipeline().config          # M1 v1 geometry + config/perception.yaml, as used live
SENSORS = CONFIG["tof"]
L = CONFIG["L_m"]


# ---------------------------------------------------------------- the approach simulator

def horizontal_beam(sensors, slot, riser_x, step_h):
    s = sensors[slot]
    if s["z_floor_m"] < step_h and riser_x > s["x_m"]:
        d = riser_x - s["x_m"]
        return d if d <= 1.2 else FAR
    return FAR


def angled_beam(riser_x, step_h, sensors=None):
    s = (sensors or SENSORS)[2]
    a = s["down_rad"]
    t_floor = s["z_floor_m"] / math.sin(a)
    if s["x_m"] + t_floor * math.cos(a) <= riser_x:                       # lands on the floor before the step
        return t_floor
    z_face = s["z_floor_m"] - (riser_x - s["x_m"]) * math.tan(a)
    if z_face > step_h:                                                   # passes over the riser, lands on the top
        return (s["z_floor_m"] - step_h) / math.sin(a)
    return (riser_x - s["x_m"]) / math.cos(a)                             # hits the riser face


def readings(riser_x, step_h, rng=None, noise=0.0, sensors=None):
    sensors = sensors or SENSORS
    r = [horizontal_beam(sensors, 0, riser_x, step_h), horizontal_beam(sensors, 1, riser_x, step_h),
         angled_beam(riser_x, step_h, sensors), 0.25, 0.25, 0.25, 0.25]
    if rng:
        r = [v + rng.gauss(0, noise) if isinstance(v, float) else v for v in r]
    return r


def approach(step_h, noise=0.0, seed=1, config=None):
    """Drive toward a step: riser from 0.45 m ahead of the body origin to 0.13 m, 5 mm per sample.
    Returns [(riser_x, kind, height_m)]. Starts with 6 flat samples so the filter is full."""
    config = config or CONFIG
    terrain = Terrain(config)
    rng = random.Random(seed)
    for _ in range(6):
        terrain.update(readings(2.0, 0.0, sensors=config["tof"]), 0, 0, False)
    out, x = [], 0.45
    while x >= 0.13:
        ahead = terrain.update(readings(x, step_h, rng, noise, config["tof"]), 0, 0, False)["ahead"]
        out.append((x, ahead["kind"], ahead.get("height_m")))
        x -= 0.005
    return out


def kinds(run):
    return [k for _, k, _ in run]


# ---------------------------------------------------------------- bug 2 + 3 + 5: steps while approaching

def test_flat_floor_stays_clear():
    assert set(kinds(approach(0.0))) == {"clear"}


@pytest.mark.parametrize("h", [0.050, 0.065, 0.080])
def test_a_tall_step_is_never_climbable_while_approaching(h):
    """Bug 2: 50-80 mm steps showed climb_candidate for 1.65 s at 25-20 cm."""
    run = approach(h)
    assert "climb_candidate" not in kinds(run), [(round(x, 3), k, hh) for x, k, hh in run if k == "climb_candidate"][:3]
    assert kinds(run)[-5:] == ["go_around"] * 5


@pytest.mark.parametrize("h", [0.030, 0.040])
def test_a_step_above_the_robots_capacity_is_never_climbable(h):
    """Bug 3 + 5: 40 mm read `clear`; 30 mm is above the 26 mm the robot can climb."""
    run = approach(h)
    assert "climb_candidate" not in kinds(run)
    assert kinds(run)[-5:] == ["go_around"] * 5, kinds(run)[-8:]


@pytest.mark.parametrize("h", [0.015, 0.020])
def test_a_low_step_is_seen_but_never_called_climbable_on_the_angled_beams_word(h):
    """Bug 3: 20 mm read `clear`; the front_low beam (44.6 mm) passes over it. Now the angled beam makes it go_around.
    It cannot be climb_candidate: one angled beam cannot tell a low step's top from a taller step's face."""
    run = approach(h)
    assert kinds(run)[-5:] == ["go_around"] * 5, kinds(run)[-8:]
    assert "climb_candidate" not in kinds(run)
    first_seen = next(i for i, k in enumerate(kinds(run)) if k != "clear")
    assert kinds(run)[first_seen] == "go_around"


@pytest.mark.parametrize("h", [0.020, 0.023])
def test_when_m1_lowers_front_low_a_climbable_step_becomes_climb_candidate(h):
    """The real fix for bug 3 is M1's: with front_low at 15 mm the low beam sees the riser and the normal rule works."""
    cfg = copy.deepcopy(CONFIG)
    cfg["tof"][1]["z_floor_m"] = 0.015
    run = approach(h, config=cfg)
    assert kinds(run)[-5:] == ["climb_candidate"] * 5, kinds(run)[-8:]
    assert run[-1][2] == pytest.approx(h, abs=3 * MM)
    assert not any(k == "climb_candidate" for x, k, hh in run if hh is not None and hh > 0.026 + 0.003)


@pytest.mark.parametrize("h", [0.030, 0.040, 0.050])
def test_with_front_low_lowered_a_step_above_the_limit_is_still_not_climbable(h):
    cfg = copy.deepcopy(CONFIG)
    cfg["tof"][1]["z_floor_m"] = 0.015
    run = approach(h, config=cfg)
    assert "climb_candidate" not in kinds(run) and kinds(run)[-5:] == ["go_around"] * 5


@pytest.mark.parametrize("h", [0.050, 0.065, 0.080])
@pytest.mark.parametrize("seed", range(5))
def test_sensor_noise_never_makes_a_tall_step_climbable(h, seed):
    assert "climb_candidate" not in kinds(approach(h, noise=0.003, seed=seed))      # 3 mm noise (VL53L0X accuracy)


def test_the_climb_limit_comes_from_the_config_and_defaults_to_30_percent_of_h():
    cfg = copy.deepcopy(CONFIG)
    assert cfg["climb_limit_m"] == pytest.approx(0.026)                        # config/perception.yaml, M4's measured capacity
    del cfg["climb_limit_m"]
    t = Terrain(cfg)
    assert t.climb_limit == pytest.approx(0.3 * cfg["H_m"])                    # the old rule when nothing is configured


# ---------------------------------------------------------------- bug 1: bridge mode with real telemetry

class NoCamera:
    def current(self):
        return None


def test_bridge_loop_understands_protocol_h_telemetry():
    websockets = pytest.importorskip("websockets")
    from websockets.asyncio.server import serve
    from laptop.perception.__main__ import bridge_loop

    got = []

    async def handler(ws):
        async def send():
            while True:
                tof_mm = [1500, 1500, round(angled_beam(2.0, 0.0) * 1000), 250, 250, 270, 270]    # 1500 mm: beyond the 1.2 m range
                await ws.send(json.dumps({"topic": "telemetry", "data": {
                    "tof_mm": tof_mm, "roll": 0.0, "pitch": 0.0, "upside_down": 0}}))
                await asyncio.sleep(0.02)
        task = asyncio.create_task(send())
        try:
            async for raw in ws:
                m = json.loads(raw)
                if m.get("topic") == "perception":
                    got.append(m["data"])
        finally:
            task.cancel()

    async def go():
        server = await serve(handler, "127.0.0.1", 0)
        port = list(server.sockets)[0].getsockname()[1]
        task = asyncio.create_task(bridge_loop(Terrain(CONFIG), f"ws://127.0.0.1:{port}", NoCamera()))
        t0 = time.monotonic()
        while time.monotonic() - t0 < 4 and not any(p["ahead"]["kind"] == "clear" for p in got):
            await asyncio.sleep(0.05)
        task.cancel()
        server.close()

    asyncio.run(go())
    assert got, "no perception message arrived"
    assert any(p["ahead"]["kind"] == "clear" for p in got), "every packet was answered with: " + str({p["ahead"]["kind"] for p in got})
    assert any(p["walls"]["left"] for p in got)


# ---------------------------------------------------------------- bug 4: far or tiny marker

def marker_frame(side_px, cx=160, cy=120):
    import cv2
    aruco = cv2.aruco
    big = aruco.generateImageMarker(aruco.getPredefinedDictionary(getattr(aruco, CONFIG["goal_marker"]["dictionary"])),
                                    CONFIG["goal_marker"]["id"], 600)
    small = cv2.resize(big, (side_px, side_px), interpolation=cv2.INTER_AREA)
    frame = np.full((240, 320), 255, np.uint8)
    frame[cy - side_px // 2: cy - side_px // 2 + side_px, cx - side_px // 2: cx - side_px // 2 + side_px] = small
    return cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)


def detect(side_px):
    from laptop.perception.vision import GoalMarker
    return GoalMarker(CONFIG["goal_marker"]).detect(marker_frame(side_px))


def expected_body_x(side_px):
    gm = CONFIG["goal_marker"]
    return gm["intrinsics"][0][0] * gm["marker_side_m"] / side_px + gm["camera_origin_body_m"][0]


def test_a_marker_at_one_metre_is_found_within_25_mm():
    r = detect(24)                                                              # 24 px = 1.0 m with this camera
    assert r is not None and abs(r["position_body_m"][0] - expected_body_x(24)) < 0.025


@pytest.mark.parametrize("side_px", [8, 10, 12, 14])
def test_a_marker_that_is_too_small_or_too_far_is_rejected(side_px):
    """Bug 4: at 2.5 m (10 px) the marker was reported 0.5 m wrong. Now: under 15 px or beyond 1.8 m = no marker."""
    assert detect(side_px) is None


def test_marker_corner_refinement_is_on():
    from laptop.perception.vision import GoalMarker
    import cv2
    det = GoalMarker(CONFIG["goal_marker"]).detector
    assert det.getDetectorParameters().cornerRefinementMethod == cv2.aruco.CORNER_REFINE_SUBPIX


# ---------------------------------------------------------------- weak points

def clear_samples(extra=None):
    r = [FAR, FAR, angled_beam(2.0, 0.0), 0.29, 0.25, 0.29, 0.25]
    return r if extra is None else extra


def test_after_a_reset_the_result_is_unknown_until_three_readings_are_in():
    cfg = copy.deepcopy(CONFIG)
    assert cfg["warmup_samples"] == 3                                          # live config
    t = Terrain(cfg)
    wall_ahead = [0.80, 0.80] + clear_samples()[2:]                              # finite readings go through the median filter
    assert [t.update(wall_ahead, 0, 0, False)["ahead"]["kind"] for _ in range(4)] == ["unknown", "unknown", "clear", "clear"]
    t.reset()
    assert t.update(wall_ahead, 0, 0, False)["ahead"]["kind"] == "unknown"
    assert t.update([FAR, FAR] + clear_samples()[2:], 0, 0, False)["ahead"]["kind"] == "clear"   # "nothing in range" needs no history


def test_one_reading_is_enough_when_no_warmup_is_configured():
    cfg = copy.deepcopy(CONFIG)
    cfg["warmup_samples"] = 1                                                  # M3's own tests and --once work like this
    assert Terrain(cfg).update([0.80, 0.80] + clear_samples()[2:], 0, 0, False)["ahead"]["kind"] == "clear"


def wall_angles(smoothing, noise=0.005, n=200, seed=4):
    cfg = copy.deepcopy(CONFIG)
    cfg["wall_smoothing"], cfg["warmup_samples"] = smoothing, 1
    t = Terrain(cfg)
    rng = random.Random(seed)
    out = []
    for _ in range(n):
        s = [FAR, FAR, angled_beam(2.0, 0.0)] + [0.30 + rng.gauss(0, noise) for _ in range(4)]
        w = t.update(s, 0, 0, False)["walls"]["left"]
        if w:
            out.append(math.degrees(w["angle_rad"]))
    return out[20:]


def test_wall_angle_smoothing_cuts_the_noise_and_keeps_a_steady_wall_exact():
    plain, smooth = wall_angles(0.0), wall_angles(0.5)
    assert np.std(smooth) < 0.8 * np.std(plain), (np.std(plain), np.std(smooth))
    cfg = copy.deepcopy(CONFIG)
    cfg["wall_smoothing"], cfg["warmup_samples"] = 0.5, 1
    t = Terrain(cfg)
    s = [FAR, FAR, angled_beam(2.0, 0.0), 0.29, 0.25, 0.29, 0.25]
    angles = {round(t.update(s, 0, 0, False)["walls"]["left"]["angle_rad"], 12) for _ in range(10)}
    assert len(angles) == 1                                                    # a steady wall: no change from smoothing


def test_the_stance_adapter_moves_the_sensors_but_never_changes_h():
    pipe = m3_bridge.make_pipeline()
    adapter = m3_bridge.StanceAdapter(pipe)
    h_before = pipe.terrain.H
    z_before = [s["z_floor_m"] for s in pipe.terrain.sensors]
    feet = []
    for _ in range(6):
        feet += [0.1, 0.1, -0.0854]                                             # the zero-pose stance (body origin 85.4 mm up)
    adapter.process({"topic": "telemetry", "data": {"tof_mm": [800, 800, 200, 840, 840, 240, 240], "roll": 0.0,
                                                     "pitch": 0.0, "upside_down": 0, "foot_pos": feet}})
    assert pipe.terrain.H == h_before                                           # H (and so the climb limit) stays
    assert [s["z_floor_m"] for s in pipe.terrain.sensors] != z_before           # but the sensor heights followed the stance


def test_the_cpp_python_parity_test_runs_instead_of_being_skipped():
    exe = M3 / "build" / "orientation_cli.exe"
    assert exe.exists(), "run_tests.sh must build tools/perception/orientation_cli.cpp to build/orientation_cli.exe"
