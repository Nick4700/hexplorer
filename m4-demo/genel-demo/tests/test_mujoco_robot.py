"""MuJoCo robotu gercek UDP protokolunun arkasinda: bridge <-UDP-> MuJoCo robot, WebSocket'ten bir test istemcisi.

Calistir:  python genel_demo.py test-mujoco     (ya da: pytest tests/test_mujoco_robot.py)
Testler gercek zamanli kosar (fizik duvar saatiyle ilerler), toplam yaklasik 40 s.
"""
import asyncio
import json
import math
import sys
import time
from pathlib import Path

import pytest
from websockets.asyncio.client import connect

pytest.importorskip("mujoco")
HERE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(HERE))
import mujoco_robot as mr  # noqa: E402  (m5-demo yollarini da ekler)
import bridge as bridge_mod  # noqa: E402
import hexproto as hp  # noqa: E402

if mr.vr.find_m4_dir() is None:
    pytest.skip("m4-demo bulunamadi", allow_module_level=True)


class System:
    async def __aenter__(self):
        self.bridge, self.bt, self.server, self.btask = await bridge_mod.start(
            robot_port=9, telemetry_port=0, ws_port=0, udp_host="127.0.0.1", record_dir=None)
        tport = self.bt.get_extra_info("sockname")[1]
        self.robot, self.rt, self.rtask = await mr.serve(host="127.0.0.1", port=0, telemetry_port=tport, boot_s=0.2)
        self.bridge.robot = ("127.0.0.1", self.rt.get_extra_info("sockname")[1])
        self.ws = await connect("ws://127.0.0.1:%d" % list(self.server.sockets)[0].getsockname()[1])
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

    async def drive(self, seconds, v=0.0, w=0.0):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            await self.send("cmd_remote", {"v_forward": v, "yaw_rate": w})
            await asyncio.sleep(0.05)

    async def __aexit__(self, *exc):
        self.reader.cancel()
        await self.ws.close()
        for t in (self.btask, self.rtask):
            t.cancel()
        self.server.close()
        self.bt.close()
        self.rt.close()


def run(coro):
    return asyncio.run(asyncio.wait_for(coro, 90))


def test_stands_still_and_level():
    async def go():
        async with System() as s:
            await s.send("mode", {"armed": True})
            await s.drive(3.0)
            tel = s.last("telemetry")
            assert abs(tel["roll"]) < math.radians(2) and abs(tel["pitch"]) < math.radians(2), tel
            assert not tel["upside_down"]
            assert len(tel["q_cmd"]) == 18
            x, y, z, *_ = s.robot.motion.pose()
            assert math.hypot(x, y) < 0.01, "duran robot kaymamali"
            assert 0.03 < z < 0.1, z
    run(go())


def test_tof_sees_the_physical_arena_walls():
    """Sol on sensor (slot 3), robot (-0.4,-0.3) konumunda dururken kuzey duvara (y=0.6) bakar: 0.6 - (-0.3 + 0.06)."""
    async def go():
        async with System() as s:
            await s.send("mode", {"armed": True})
            await s.drive(2.0)
            left_front = s.last("telemetry")["tof_mm"][3]
            assert abs(left_front - 840) < 40, left_front
            n_walls = sum(1 for i in range(s.robot.motion.model.ngeom)
                          if (s.robot.motion.model.geom(i).name or "").startswith("arena_wall"))
            assert n_walls == 8, "4 dis duvar + 4 blok duvari fizik modelinde"
    run(go())


def test_walks_forward_with_real_physics():
    """Fizik hizi, M4'un gait matematiginin ongordugu hizla (motion.v_actual) ayni olmali (M4 STATUS: %101)."""
    async def go():
        async with System() as s:
            await s.send("params", {"step_height": 0.02})    # config'deki 30 mm bu bacaklara fazla (README, acik nokta)
            await s.send("mode", {"armed": True})
            await s.drive(1.0)
            v_cmd = 0.04
            await s.drive(4.0, v=v_cmd)             # hizlanma
            p0, t0 = s.robot.motion.pose(), time.monotonic()
            await s.drive(8.0, v=v_cmd)
            p1, t1 = s.robot.motion.pose(), time.monotonic()
            speed = math.hypot(p1[0] - p0[0], p1[1] - p0[1]) / (t1 - t0)
            predicted = s.robot.motion.v_actual
            tel = s.last("telemetry")
            print(f"\nMuJoCo yuruyus: komut {v_cmd * 1000:.0f} mm/s, M4 matematigi {predicted * 1000:.1f} mm/s, "
                  f"fizik {speed * 1000:.1f} mm/s (%{100 * speed / predicted:.0f}), "
                  f"roll {math.degrees(tel['roll']):.1f} pitch {math.degrees(tel['pitch']):.1f} deg, "
                  f"en yuklu servo %{100 * s.robot.motion.torque_frac:.0f}")
            assert predicted > 0.85 * v_cmd, "20 mm adim yuksekliginde komut kisaltilmamali"
            assert 0.85 * predicted < speed < 1.15 * predicted, (speed, predicted)
            assert not tel["upside_down"]
            assert abs(tel["roll"]) < math.radians(8) and abs(tel["pitch"]) < math.radians(8)
            assert abs(p1[1] - p0[1]) < 0.25 * math.hypot(p1[0] - p0[0], p1[1] - p0[1]) + 0.01, "yan kayma kucuk olmali"
    run(go())


def test_turns_in_place_and_telemetry_yaw_follows_physics():
    async def go():
        async with System() as s:
            await s.send("mode", {"armed": True})
            await s.drive(1.0)
            await s.drive(8.0, w=0.3)
            yaw = s.last("telemetry")["yaw"]
            _, _, _, phys_yaw, *_ = s.robot.motion.pose()
            assert abs(math.atan2(math.sin(yaw - phys_yaw), math.cos(yaw - phys_yaw))) < 0.05
            assert abs(yaw) > math.radians(10), "fizik robotu gercekten dondu"
    run(go())


def test_stop_and_watchdog_still_work_with_physics():
    async def go():
        async with System() as s:
            await s.send("mode", {"armed": True})
            await s.drive(1.0, v=0.04)
            await s.send("mode", {"action": "stop"})
            await s.drive(0.5)
            assert hp.STATES[s.robot.state] == "estop"
    run(go())
