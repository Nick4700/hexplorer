"""M2 firmware behind M5's REAL bridge (and M4's library for the limit check). Needs m2-demo, m4-demo and m5-demo.
M2 alone runs the same cases against a stand-in bridge: m2-demo/firmware/test/test_firmware_udp.py.
Run:  python genel_demo.py test-m2-bridge

Original description:

1. the generated table is up to date;  2. the firmware core's C++ unit tests (make test);  3. the ESP32 sources compile
against Arduino stubs (-Werror);  4. the firmware core runs as a UDP server (build/m2_sim) behind M5's REAL bridge, the same
bridge and protocol code the dashboard uses: link rates, arming, walking, e-stop, link loss <= 1 s, resume, battery, faults,
garbage packets.

Run:  ~/venvs/genel-demo/bin/python -m pytest tests -s        (about 1 minute; the battery test is real time)
"""
import asyncio
import json
import math
import os
import random
import socket
import subprocess
import sys
import time
from pathlib import Path

import pytest
from websockets.asyncio.client import connect

HERE = Path(__file__).resolve().parent
GENEL = HERE.parents[1]
M2 = GENEL / "m2-demo"
FW = M2 / "firmware"
M5 = GENEL / "m5-demo"
for p_ in (M5 / "laptop" / "bridge", M5 / "laptop" / "common", GENEL / "m4-demo" / "gait" / "python"):
    sys.path.insert(0, str(p_))
import bridge as bridge_mod  # noqa: E402
import hexproto as hp  # noqa: E402


def sh(*cmd, **kw):
    return subprocess.run(cmd, cwd=FW, capture_output=True, text=True, **kw)


@pytest.fixture(scope="session", autouse=True)
def built():
    r = sh("make", "PYTHON=" + sys.executable, "build/m2_sim", "build/test_core")
    assert r.returncode == 0, r.stdout + r.stderr


def free_udp_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


# ------------------------------------------------------------------ 4: the firmware behind M5's bridge

class Robot:
    """m2_sim as a subprocess, plus M5's bridge talking to it exactly as it talks to the real robot."""

    def __init__(self, tmp, *sim_args):
        self.tmp, self.sim_args = tmp, sim_args

    async def __aenter__(self):
        self.port = free_udp_port()
        self.bridge, self.bt, self.server, self.btask = await bridge_mod.start(
            robot_port=self.port, telemetry_port=0, ws_port=0, udp_host="127.0.0.1", record_dir=self.tmp)
        tport = self.bt.get_extra_info("sockname")[1]
        self.proc = subprocess.Popen([str(FW / "build" / "m2_sim"), "--port", str(self.port), "--tele-port", str(tport),
                                      *self.sim_args], stderr=subprocess.PIPE, text=True)
        self.ws = await connect("ws://127.0.0.1:%d" % list(self.server.sockets)[0].getsockname()[1])
        self.inbox = []
        self.reader = asyncio.create_task(self._read())
        await asyncio.sleep(0.5)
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

    async def until(self, pred, timeout=3.0, what=""):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            tel = self.last("telemetry")
            if tel and pred(tel):
                return time.monotonic() - t0
            await asyncio.sleep(0.01)
        raise AssertionError("timeout waiting for %s; last telemetry %s" % (what, {k: v for k, v in (self.last("telemetry") or {}).items() if k in ("state_name", "fault_names", "battery_state")}))

    async def __aexit__(self, *exc):
        self.reader.cancel()
        await self.ws.close()
        self.btask.cancel()
        self.server.close()
        self.bt.close()
        self.bridge.rec.close()
        self.proc.kill()
        self.proc.wait()


def run(coro, timeout=60):
    return asyncio.run(asyncio.wait_for(coro, timeout))


def stand_q():
    import re
    txt = (FW / "src" / "generated" / "hex_tables.h").read_text()
    body = txt[txt.index("kStandQ"):]
    body = body[:body.index("};")]
    return [float(x) for x in re.findall(r"(-?[0-9.]+(?:e-?\d+)?)f", body)][:18]


def max_dist(q, ref):
    return max(abs(a - b) for a, b in zip(q, ref))


def test_link_arming_walking_estop_and_resume(tmp_path):
    ref = stand_q()

    async def go():
        async with Robot(tmp_path) as r:
            await asyncio.sleep(2.0)
            st = r.last("status")
            assert st["link"] == "up"
            assert 40 <= st["telemetry_hz"] <= 55, st                  # M2 P2: telemetry at the nominal 50 Hz
            assert 17 <= st["command_hz"] <= 22, st
            tel = r.last("telemetry")
            assert tel["state_name"] == "idle" and tel["fault_names"] == []
            assert len(tel["q_cmd"]) == 18 and len(tel["tof_mm"]) == 7
            assert tel["bus_voltage"] == pytest.approx(8.2, abs=0.01)

            # not armed: nothing moves, however many commands arrive
            await r.send("cmd_remote", {"v_forward": 0.04})
            await asyncio.sleep(0.3)
            assert r.last("telemetry")["state_name"] == "idle"

            # arm
            await r.send("mode", {"armed": True})
            await r.until(lambda t: t["state_name"] in ("armed", "active"), 1.0, "armed")
            await r.until(lambda t: t["state_name"] == "active", 2.0, "active")
            assert max_dist(r.last("telemetry")["q_cmd"], ref) < 1e-4  # M4's stand pose

            # walk (the stub sweeps the femurs; the real gait comes from M4's library)
            import hexlib
            worst, swing = 0.0, 0
            t0 = time.monotonic()
            while time.monotonic() - t0 < 1.5:
                await r.send("cmd_remote", {"v_forward": 0.04})
                await asyncio.sleep(0.05)
                tel = r.last("telemetry")
                swing |= tel["swing_mask"]
                worst = max(worst, max_dist(tel["q_cmd"], ref))
                for leg in range(6):
                    assert hexlib.check_limits(tel["q_cmd"][3 * leg:3 * leg + 3], 0.0) == 0
            assert swing != 0 and worst > 0.05

            # link loss from a moving pose: stable stop within 1 s of the last command (M2 P3)
            await r.send("cmd_remote", {"v_forward": 0.04})
            await asyncio.sleep(0.2)
            last_sent = r.bridge.cmd_times[-1]
            good_robot = r.bridge.robot
            r.bridge.robot = ("127.0.0.1", free_udp_port())             # commands now go nowhere (hotspot switched off)
            await r.until(lambda t: "comm_lost" in t["fault_names"], 2.0, "comm_lost flag")
            # the sweep passes through the stand pose twice a cycle, so also require that the gait has stopped
            await r.until(lambda t: max_dist(t["q_cmd"], ref) < 1e-3 and t["swing_mask"] == 0, 3.0, "stand pose after link loss")
            t_stand = time.monotonic() - last_sent
            print("\n  link loss: stand pose %.0f ms after the last command the robot could have received (promise: < 1000 ms)" % (t_stand * 1000))
            assert t_stand < 1.0
            tel = r.last("telemetry")
            assert "comm_lost" in tel["fault_names"] and tel["state_name"] == "active"
            r.bridge.robot = good_robot                                 # the link returns: the next valid command resumes
            await r.send("cmd_remote", {"v_forward": 0.04})
            await r.until(lambda t: "comm_lost" not in t["fault_names"], 2.0, "comm_lost cleared")
            assert r.last("telemetry")["state_name"] == "active"

            # dashboard e-stop: stop passes at once and is held until disarm
            t_e = time.monotonic()
            await r.send("estop", {})
            await r.until(lambda t: t["state_name"] == "estop", 1.0, "estop")
            print("  dashboard e-stop -> robot state estop in %.0f ms" % ((time.monotonic() - t_e) * 1000))
            assert "estop" in r.last("telemetry")["fault_names"]
            await r.send("cmd_remote", {"v_forward": 0.04})
            await asyncio.sleep(0.4)
            assert r.last("telemetry")["state_name"] == "estop"
            await r.send("mode", {"armed": False})
            await r.until(lambda t: t["state_name"] == "idle", 1.0, "idle after disarm")
            await r.send("mode", {"armed": True})                        # and it can be armed again
            await r.until(lambda t: t["state_name"] == "active", 2.5, "active again")
    run(go())


def test_garbage_packets_do_not_disturb_the_robot(tmp_path):
    async def go():
        async with Robot(tmp_path) as r:
            await r.send("mode", {"armed": True})
            await r.until(lambda t: t["state_name"] == "active", 3.0, "active")
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            rng = random.Random(7)
            cmd = hp.default_command(seq=10 ** 6)
            cmd["armed"] = 1                                           # a packet that slipped through would be harmless
            good = hp.pack(hp.COMMAND, cmd)
            for i in range(400):
                kind = i % 5
                if kind == 0:
                    pkt = bytes(rng.randrange(256) for _ in range(rng.randrange(0, 80)))
                elif kind == 1:
                    pkt = good[:rng.randrange(0, len(good))]
                elif kind == 2:
                    pkt = good + b"\x00" * rng.randrange(1, 9)
                elif kind == 3:
                    b = bytearray(good)
                    b[rng.randrange(0, 4)] ^= 0xFF                      # break magic or version
                    pkt = bytes(b)
                else:
                    b = bytearray(good)
                    b[10:14] = b"\x00\x00\xc0\x7f"                        # NaN in v_forward
                    pkt = bytes(b)
                sock.sendto(pkt, ("127.0.0.1", r.port))
                if i % 20 == 0:
                    await asyncio.sleep(0.02)
            await asyncio.sleep(0.5)
            tel = r.last("telemetry")
            assert tel["state_name"] == "active" and tel["fault_names"] == []
            assert r.proc.poll() is None, "the firmware core must survive any packet"
    run(go())


def test_battery_warning_then_cutoff(tmp_path):
    async def go():
        async with Robot(tmp_path, "--vbat-script", "0:8.2,1:7.0,5:6.3") as r:
            await r.send("mode", {"armed": True})
            await r.until(lambda t: t["state_name"] == "active", 3.0, "active")
            t_w = await r.until(lambda t: t["battery_state"] == 1, 8.0, "battery warning")
            tel = r.last("telemetry")
            assert "battery_warning" in tel["fault_names"] and tel["state_name"] == "active"
            await r.until(lambda t: t["battery_state"] == 2, 12.0, "battery cut-off")
            await r.until(lambda t: t["state_name"] == "fault", 1.0, "fault state")
            assert "battery_cutoff" in r.last("telemetry")["fault_names"]
            await r.send("mode", {"armed": False})
            await asyncio.sleep(0.3)
            await r.send("mode", {"armed": True})
            await asyncio.sleep(1.0)
            assert r.last("telemetry")["state_name"] == "fault", "cut-off is latched until reboot"
    run(go(), 60)


def test_missing_sensors_and_servo_driver(tmp_path):
    async def go():
        async with Robot(tmp_path, "--no-imu", "--no-ina") as r:
            await r.send("mode", {"armed": True})
            await r.until(lambda t: t["state_name"] == "active", 3.0, "active")
            names = r.last("telemetry")["faults"]
            assert names & (1 << 7) and names & (1 << 8)                # imu_missing, power_missing
        async with Robot(tmp_path, "--no-pca") as r:
            await r.send("mode", {"armed": True})
            await asyncio.sleep(1.0)
            assert r.last("telemetry")["state_name"] == "fault"
            assert r.last("telemetry")["faults"] & (1 << 10)
    run(go())
