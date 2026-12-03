"""m3_bridge.py against a STAND-IN bridge (manual 12.2): no M4, no M5 needed.

A tiny WebSocket server plays the bridge. It sends telemetry in the field format of interfaces/protocol.h
(tof_mm, roll, pitch, upside_down 0/1, foot_pos) for a robot standing in a 1.6 x 1.2 m arena at (-0.4, -0.3):
left wall 0.90 m from the body centre (sensors read 840 mm), right wall 0.30 m (240 mm), front wall 0.80 m, flat floor. It records every `perception` message.

The same four checks run against M5's real bridge and M4's robot in genel-demo/integration/ (test-m3-bridge).
Run (from m3-demo/):  ./run_tests.sh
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
M3 = HERE.parents[1]
sys.path.insert(0, str(M3 / "demo"))
sys.path.insert(0, str(M3))
warnings.simplefilter("ignore", UserWarning)
websockets = pytest.importorskip("websockets")
from websockets.asyncio.server import serve  # noqa: E402

import m3_bridge  # noqa: E402

SENSOR_DZ_DOWN = 0.02      # slot 2 (front_angled) sits 20 mm above the body origin (geometry.yaml)
DOWN_ANGLE = math.radians(30)


def telemetry(h):
    """One telemetry dict for a body origin h metres above a flat floor (feet on the floor), robot level."""
    down_mm = round((h + SENSOR_DZ_DOWN) / math.sin(DOWN_ANGLE) * 1000)
    feet = []
    for _ in range(6):
        feet += [0.1, 0.1, -h]
    return {"tof_mm": [800, 800, down_mm, 840, 840, 240, 240], "roll": 0.0, "pitch": 0.0, "upside_down": 0,
            "foot_pos": feet}


class StandInBridge:
    def __init__(self, h):
        self.h = h
        self.sending = True
        self.perception = []

    async def handler(self, ws):
        async def sender():
            while True:
                if self.sending:
                    await ws.send(json.dumps({"topic": "telemetry", "data": telemetry(self.h)}))
                await asyncio.sleep(0.02)
        task = asyncio.create_task(sender())
        try:
            async for raw in ws:
                m = json.loads(raw)
                if m.get("topic") == "perception":
                    self.perception.append(m["data"])
        finally:
            task.cancel()

    async def wait_for(self, pred, timeout=6.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.perception and pred(self.perception[-1]):
                return self.perception[-1]
            await asyncio.sleep(0.05)
        raise AssertionError("expected perception did not arrive; last: %r" % (self.perception[-1:],))


class Session:
    def __init__(self, h):
        self.fake = StandInBridge(h)

    async def __aenter__(self):
        self.server = await serve(self.fake.handler, "127.0.0.1", 0)
        port = list(self.server.sockets)[0].getsockname()[1]
        self.stop = asyncio.Event()
        self.m3 = asyncio.create_task(m3_bridge.run(f"ws://127.0.0.1:{port}", m3_bridge.make_pipeline(), self.stop))
        return self.fake

    async def __aexit__(self, *exc):
        self.stop.set()
        self.m3.cancel()
        self.server.close()


def run(coro):
    return asyncio.run(asyncio.wait_for(coro, 30))


H_ZERO_POSE, H_M4_STANCE = 0.0854, 0.0766     # the two stance definitions in the project (see STUDY.md C5)


def test_walls_and_clear_floor_from_protocol_telemetry():
    async def go():
        async with Session(H_ZERO_POSE) as fake:
            p = await fake.wait_for(lambda p: p["walls"]["left"] and p["walls"]["right"])
            assert p["walls"]["left"]["distance_m"] == pytest.approx(0.90, abs=0.03)
            assert p["walls"]["right"]["distance_m"] == pytest.approx(0.30, abs=0.03)
            assert abs(math.degrees(p["walls"]["left"]["angle_rad"])) < 4
            assert p["orientation"]["upside_down"] is False
    run(go())


@pytest.mark.parametrize("h", [H_ZERO_POSE, H_M4_STANCE])
def test_flat_floor_is_clear_at_both_stances(h):
    async def go():
        async with Session(h) as fake:
            p = await fake.wait_for(lambda p: p["ahead"]["kind"] != "unknown")
            assert p["ahead"]["kind"] == "clear", p["ahead"]
    run(go())


def test_without_stance_compensation_flat_floor_looks_like_a_ledge():
    """Control: M3's own pipeline without the stance fix calls a flat floor a ledge at the zero-pose stance."""
    pipe = m3_bridge.make_pipeline()
    kinds = [pipe.process_packet({"topic": "telemetry", "data": telemetry(H_ZERO_POSE)})["data"]["ahead"]["kind"] for _ in range(5)]
    assert kinds[:2] == ["unknown", "unknown"]                                  # warm-up: 3 readings before a result
    assert set(kinds[2:]) == {"ledge_candidate"}, kinds


def test_goes_unknown_when_telemetry_stops():
    async def go():
        async with Session(H_ZERO_POSE) as fake:
            await fake.wait_for(lambda p: p["ahead"]["kind"] == "clear")
            fake.sending = False
            await fake.wait_for(lambda p: p["ahead"]["kind"] == "unknown", timeout=5)
    run(go())
