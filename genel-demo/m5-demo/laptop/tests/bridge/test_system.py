"""End-to-end tests: virtual robot <-UDP-> bridge <-WebSocket-> a test client, all on random local ports.

These check the M5 promises that can be checked without a person: link and rates, arbitration by mode, the stop
that always passes, one-shot actions run once, stale sources, parameter clamping, the watchdog stop (with M2's
robot-side behaviour as the virtual robot plays it), recording and replay.
"""
import asyncio
import json
import math
import sys
import time
from pathlib import Path

import pytest
from websockets.asyncio.client import connect

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "sim"))
import bridge as bridge_mod  # noqa: E402
import hexproto as hp  # noqa: E402
import replay  # noqa: E402
import virtual_robot as vr  # noqa: E402

# The kinematic robot is M4's gait + C IK. M5 alone has no M4: those tests are skipped and the fake robot is used.
HAVE_M4 = vr.find_m4_dir() is not None
needs_m4 = pytest.mark.skipif(not HAVE_M4, reason="needs M4's gait/ folder (set HEX_M4_DIR, or put m4-demo/gait next to this folder)")


class System:
    def __init__(self, kind, record_dir):
        self.kind, self.record_dir = kind, record_dir

    async def __aenter__(self):
        self.bridge, self.bt, self.server, self.btask = await bridge_mod.start(
            robot_port=9, telemetry_port=0, ws_port=0, udp_host="127.0.0.1", record_dir=self.record_dir)
        tport = self.bt.get_extra_info("sockname")[1]
        self.robot, self.rt, self.rtask = await vr.serve(self.kind, host="127.0.0.1", port=0, telemetry_port=tport,
                                                         boot_s=0.2)
        self.bridge.robot = ("127.0.0.1", self.rt.get_extra_info("sockname")[1])
        self.ws_url = "ws://127.0.0.1:%d" % list(self.server.sockets)[0].getsockname()[1]
        self.ws = await connect(self.ws_url)
        self.inbox = []
        self.reader = asyncio.create_task(self._read())
        return self

    async def _read(self):
        async for raw in self.ws:
            self.inbox.append((time.monotonic(), json.loads(raw)))

    async def send(self, topic, data):
        await self.ws.send(json.dumps({"topic": topic, "data": data}))

    def last(self, topic):
        for _, m in reversed(self.inbox):
            if m["topic"] == topic:
                return m["data"]
        return None

    async def __aexit__(self, *exc):
        self.reader.cancel()
        await self.ws.close()
        for t in (self.btask, self.rtask):
            t.cancel()
        self.server.close()
        self.bt.close()
        self.rt.close()
        self.bridge.rec.close()


def run(coro):
    return asyncio.run(asyncio.wait_for(coro, 30))


@pytest.fixture(params=["fake", pytest.param("kinematic", marks=needs_m4)])
def kind(request):
    return request.param


def test_link_rates_and_config(kind, tmp_path):
    async def go():
        async with System(kind, tmp_path) as s:
            await asyncio.sleep(2.5)
            assert s.inbox[0][1]["topic"] == "config"
            cfg = s.inbox[0][1]["data"]
            assert cfg["joint_names"][:4] == ["FL_coxa", "FL_femur", "FL_tibia", "FR_coxa"] and len(cfg["joint_names"]) == 18
            st = s.last("status")
            assert st["link"] == "up"
            assert 40 <= st["telemetry_hz"] <= 55, st
            assert 17 <= st["command_hz"] <= 22, st
            assert st["latency_ms"] is not None and st["latency_ms"] < 100
            tel = [m for t, m in s.inbox if m["topic"] == "telemetry" and t > s.inbox[-1][0] - 1.0]
            assert len(tel) >= 15, "UI telemetry well above the 5 Hz twin promise (P1)"
            assert len(s.last("telemetry")["q_cmd"]) == 18
    run(go())


def test_arbitration_by_mode(tmp_path):
    async def go():
        async with System("fake", tmp_path) as s:
            await s.send("mode", {"armed": True})
            for _ in range(10):
                await s.send("cmd_remote", {"v_forward": 0.03})
                await s.send("cmd_auto", {"v_forward": -0.02})
                await asyncio.sleep(0.05)
            assert math.isclose(s.robot.cmd["v_forward"], 0.03, abs_tol=1e-6), "remote mode uses cmd_remote"
            await s.send("mode", {"mode": "autonomous"})
            for _ in range(10):
                await s.send("cmd_remote", {"v_forward": 0.03})
                await s.send("cmd_auto", {"v_forward": -0.02})
                await asyncio.sleep(0.05)
            assert math.isclose(s.robot.cmd["v_forward"], -0.02, abs_tol=1e-6), "autonomous mode uses cmd_auto"
            assert s.robot.cmd["mode"] == hp.MODE_AUTONOMOUS
    run(go())


def test_stale_source_means_no_motion(tmp_path):
    async def go():
        async with System("fake", tmp_path) as s:
            await s.send("mode", {"armed": True})
            await s.send("cmd_remote", {"v_forward": 0.03, "yaw_rate": 0.2})
            await asyncio.sleep(0.2)
            assert s.robot.cmd["v_forward"] > 0
            await asyncio.sleep(0.6)  # gamepad / tab went quiet
            assert s.robot.cmd["v_forward"] == 0 and s.robot.cmd["yaw_rate"] == 0
    run(go())


@pytest.mark.parametrize("sender", ["dashboard_estop", "cmd_auto_stop", "cmd_remote_stop_in_auto_mode"])
def test_stop_always_passes_and_runs_once(sender, tmp_path):
    async def go():
        async with System("fake", tmp_path) as s:
            await s.send("mode", {"armed": True, "mode": "autonomous"})
            for _ in range(5):
                await s.send("cmd_auto", {"v_forward": 0.04})
                await asyncio.sleep(0.05)
            t0 = time.monotonic()
            if sender == "dashboard_estop":
                await s.send("estop", {})
            elif sender == "cmd_auto_stop":
                await s.send("cmd_auto", {"action": "stop"})
            else:
                await s.send("cmd_remote", {"action": "stop"})  # remote is not the active source, stop still passes
            while hp.STATES[s.robot.state] != "estop":
                await asyncio.sleep(0.005)
                assert time.monotonic() - t0 < 0.2, "stop must not wait"
            await asyncio.sleep(0.5)  # 10 more command packets carry the same counter
            assert s.robot.actions_run.count("stop") == 1
            assert s.robot.cmd["v_forward"] == 0
            assert "estop" in s.last("telemetry")["fault_names"]
            await s.send("mode", {"armed": False})  # disarm clears the e-stop
            await asyncio.sleep(0.2)
            assert hp.STATES[s.robot.state] == "idle"
    run(go())


def test_params_are_clamped_to_config(tmp_path):
    async def go():
        async with System("fake", tmp_path) as s:
            cfg = hp.gait_param_config()
            await s.send("params", {"gait": "wave", "step_height": 5.0, "step_length": -1, "speed": 0.7})
            await asyncio.sleep(0.15)
            c = s.robot.cmd
            assert hp.GAITS[c["gait"]] == "wave"
            assert math.isclose(c["step_height"], cfg["step_height"]["max"], rel_tol=1e-6)
            assert math.isclose(c["step_length"], cfg["step_length"]["min"], abs_tol=1e-9)
            assert math.isclose(c["speed"], 0.7, rel_tol=1e-6)
    run(go())


def test_watchdog_stops_robot_when_bridge_dies(tmp_path):
    async def go():
        async with System("kinematic" if HAVE_M4 else "fake", tmp_path) as s:
            await s.send("mode", {"armed": True})
            for _ in range(30):
                await s.send("cmd_remote", {"v_forward": 0.04})
                await asyncio.sleep(0.05)
            assert hp.STATES[s.robot.state] == "active" and s.robot.motion.swing_mask
            s.btask.cancel()  # the laptop / hotspot is gone: no more commands
            t0 = time.monotonic()
            while s.robot.motion.swing_mask or s.robot.motion.v_actual:
                await asyncio.sleep(0.01)
                assert time.monotonic() - t0 < 1.0, "stable stop within 1 s (M2 P3)"
            assert s.robot.comm_ok(time.monotonic()) is False
    run(go())


@needs_m4
def test_kinematic_robot_uses_m4_ik(tmp_path):
    async def go():
        async with System("kinematic", tmp_path) as s:
            await s.send("mode", {"armed": True})
            await asyncio.sleep(1.0)  # standing, rate limiter settled
            hexlib = s.robot.motion.hexlib
            q = s.last("telemetry")["q_cmd"]
            h0 = hp.zero_pose_femur_height(hp.geometry())  # body_height 0 = zero pose (protocol.h)
            for i, leg in enumerate(hp.LEG_ORDER):         # wire order L1 R1 L2 R2 L3 R3
                expect = hexlib.ik(hexlib.leg_index(leg), *hexlib.nominal_foot(leg, h0))
                assert all(math.isclose(a, b, abs_tol=1e-4) for a, b in zip(q[3 * i:3 * i + 3], expect)), leg
            feet_z = s.last("telemetry")["foot_pos"][2::3]
            assert all(math.isclose(z, feet_z[0], abs_tol=1e-4) for z in feet_z), "all feet on the floor"
    run(go())


@needs_m4
def test_kinematic_robot_legs_move_when_walking(tmp_path):
    async def go():
        async with System("kinematic", tmp_path) as s:
            await s.send("mode", {"armed": True})
            await s.send("params", {"step_height": 0.015})
            femur = []
            for _ in range(40):
                await s.send("cmd_remote", {"v_forward": 0.04})
                await asyncio.sleep(0.05)
                femur.append(s.last("telemetry")["q_cmd"][7])  # L2 (ML) femur
            assert max(femur) - min(femur) > math.radians(10), "the femur must swing visibly while walking"
            assert abs(s.robot.motion.v_actual - 0.04) < 1e-6
    run(go())


@needs_m4
def test_limit_guard_keeps_every_pose_inside_the_joint_limits(tmp_path):
    """M4's finding: from the standing pose the legs only fit about 15 mm step height with 40 mm steps (config max
    since 2026-12-06), and steps above about 50 mm do not fit. The robot does not command a pose outside the limits:
    it makes the step smaller and says so (fault bit "limited"), and never reports joint_limit."""
    async def go():
        async with System("kinematic", tmp_path) as s:
            await s.send("mode", {"armed": True})
            h = hp.gait_param_config()["step_height"]["max"]
            for step, expect_limited in ((0.04, False), (0.08, True)):
                await s.send("params", {"step_height": h, "step_length": step})
                seen, feet_z = set(), []
                for i in range(60):
                    await s.send("cmd_remote", {"v_forward": 0.1, "yaw_rate": 0.6 if i > 30 else 0.0})
                    await asyncio.sleep(0.04)
                    t = s.last("telemetry")
                    seen.update(t["fault_names"])
                    feet_z += t["foot_pos"][2::3]
                assert "joint_limit" not in seen and "ik_unreachable" not in seen, (step, seen)
                assert ("limited" in seen) == expect_limited, (step, seen)
                lift = max(feet_z) - min(feet_z)
                assert lift < h + 1e-3, (h, lift)
    run(go())


@needs_m4
def test_walking_has_no_leg_jumps(tmp_path):
    """Start, turn, reverse and stop with the keys: the legs never need the servo's full speed (that would be a jump
    the rate limiter has to catch). Before the smoothing a key press or stop hit the limit at once."""
    async def go():
        async with System("kinematic", tmp_path) as s:
            m = s.robot.motion
            worst = [0.0]
            orig = m.step

            def step(dt, *a):
                q0 = list(m.q) if m.q else None
                q = orig(dt, *a)
                if q0 and dt > 0:
                    worst[0] = max(worst[0], max(abs(x - y) for x, y in zip(q, q0)) / dt / m.max_rate)
                return q
            m.step = step
            await s.send("mode", {"armed": True})
            await s.send("params", {"step_height": 0.02})
            for v, w in ((0.1, 0), (0.1, 0.6), (0, 0.6), (-0.1, 0), (0, 0), (0.1, -0.6), (0, 0)):
                for _ in range(15):
                    await s.send("cmd_remote", {"v_forward": v, "yaw_rate": w})
                    await asyncio.sleep(0.04)
            assert worst[0] < 0.8, f"a joint needed {worst[0]:.0%} of the servo speed"
    run(go())


def test_calibration_only_while_idle(tmp_path):
    async def go():
        async with System("fake", tmp_path) as s:
            await asyncio.sleep(0.4)
            await s.send("calibration", {"servo": 3, "raw_angle": 0.1})
            await asyncio.sleep(0.1)
            assert s.robot.calibration_log == [(3, pytest.approx(0.1))]
            await s.send("mode", {"armed": True})
            await asyncio.sleep(0.15)
            await s.send("calibration", {"servo": 4, "raw_angle": 0.2})
            await asyncio.sleep(0.1)
            assert len(s.robot.calibration_log) == 1, "refused while armed"
    run(go())


def test_recording_and_replay(tmp_path):
    async def go():
        async with System("fake", tmp_path) as s:
            await asyncio.sleep(1.0)
            path = s.bridge.rec.path
        packets = replay.load(path)
        assert len(packets) > 30
        # a fresh bridge, fed only by the replay
        b, bt, server, task = await bridge_mod.start(robot_port=9, telemetry_port=0, ws_port=0,
                                                     udp_host="127.0.0.1", record_dir=None)
        port = bt.get_extra_info("sockname")[1]
        await replay.play(packets, bridge=("127.0.0.1", port), speed=4.0, cmd_port=0)
        await asyncio.sleep(0.1)  # let the last datagram arrive
        assert b.tel_count == len(packets)
        task.cancel(); server.close(); bt.close()
    run(go())