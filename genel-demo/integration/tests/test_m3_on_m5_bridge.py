"""Entegrasyon: M3 istemcisi M5'in GERCEK koprusu ve M4'un kinematik sanal robotuyla.

Bu testler birden fazla modul ister (m3-demo, m4-demo, m5-demo); her modul tek basina kendi testlerini calistirir.
Calistir (genel-demo/integration/ icinden):  python genel_demo.py test-m3-bridge
"""
import asyncio
import json
import math
import sys
import time
import warnings
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
GENEL = HERE.parents[1]
M3, M4, M5 = GENEL / "m3-demo", GENEL / "m4-demo", GENEL / "m5-demo"
for p in (M3, M3 / "demo"):
    sys.path.insert(0, str(p))
warnings.simplefilter("ignore", UserWarning)

# ---------------------------------------------------------------- M5 koprusu uzerinden M3

for p in (M5 / "laptop" / "bridge", M5 / "laptop" / "common", M5 / "sim"):
    sys.path.insert(0, str(p))
import os  # noqa: E402

os.environ.setdefault("HEX_M4_DIR", str(M4))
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
            assert kinds - {"unknown"} == {"ledge_candidate"}, kinds          # "unknown" only while the filter warms up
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
