"""M2 firmware tests that need no hardware and NO OTHER MODULE.

1. the generated table is up to date;  2. the firmware core's C++ unit tests (make test);  3. the ESP32 sources compile
against Arduino stubs (-Werror);  4. the firmware core runs as a UDP server (build/m2_sim) and a STAND-IN BRIDGE (manual 12.2)
talks to it with the Python mirror of protocol.h: link rates, arming, walking, e-stop, link loss <= 1 s, resume, battery,
faults, garbage packets.

The same cases run behind M5's real bridge in genel-demo/integration/ (python genel_demo.py test-m2-bridge).
Run (from m2-demo/):  ./run_tests.sh          (about 1 minute; the battery test is real time)
"""
import asyncio
import collections
import math
import os
import random
import socket
import subprocess
import sys
import time
from pathlib import Path

import pytest

M2 = Path(__file__).resolve().parents[2]            # m2-demo/
FW = M2 / "firmware"
sys.path.insert(0, str(M2 / "laptop" / "common"))
import hexproto as hp  # noqa: E402  (the Python mirror of interfaces/protocol.h, a copy of laptop/common/)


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


# ------------------------------------------------------------------ 1-3: static checks

def test_generated_table_is_up_to_date():
    r = sh(sys.executable, "../tools/gen_tables.py", "--check")
    assert r.returncode == 0, r.stdout


def test_core_unit_tests():
    r = sh("./build/test_core")
    print(r.stdout[-1500:])
    assert r.returncode == 0, r.stdout
    assert " 0 failed" in r.stdout


@pytest.mark.parametrize("src", ["hal_esp32.cpp", "udp_link.cpp", "main.cpp"])
def test_esp32_sources_compile_against_stubs(src):
    r = sh("g++", "-std=gnu++17", "-fsyntax-only", "-Wall", "-Wextra", "-Werror", "-Itest/stubs", "-Isrc",
           "-I../interfaces", "src/esp32/" + src)
    assert r.returncode == 0, r.stderr


def test_wire_sizes_match_the_python_mirror():
    r = sh("./build/test_core", "struct_sizes_match_the_wire_protocol")
    line = [ln for ln in r.stdout.splitlines() if "sizeof header" in ln][0].split()
    got = dict(zip(line[1::2], map(int, line[2::2])))
    assert got["command"] == hp.size(hp.COMMAND)
    assert got["telemetry"] == hp.size(hp.TELEMETRY)
    assert got["calibration"] == hp.size(hp.CALIBRATION)
    assert got["header"] == hp.size(hp.HEADER)


# ------------------------------------------------------------------ 4: the firmware behind a stand-in bridge

class StandInBridge:
    """The bridge's job towards the robot, in 80 lines: send the full command state at 20 Hz, one-shot actions with a
    counter, stop at once; decode telemetry like the real bridge (state name, fault names). Same UDP, same packets."""

    def __init__(self, robot_port):
        self.robot = ("127.0.0.1", robot_port)
        self.cmd = hp.default_command()
        self.cmd["armed"] = 0
        self.seq = 0
        self.cmd_times = collections.deque(maxlen=200)
        self.tel_times = collections.deque(maxlen=400)
        self.tel = None
        self.motion = (0.0, 0.0, 0.0)
        self.motion_t = 0.0

    # ---- UDP
    def connection_made(self, transport):
        self.transport = transport

    def connection_lost(self, exc):
        pass

    def error_received(self, exc):
        pass

    def datagram_received(self, data, addr):
        kind, m = hp.decode(data)
        if kind != hp.MSG_TELEMETRY:
            return
        d = {k: v for k, v in m.items() if k not in ("magic", "version", "type")}
        d["state_name"] = hp.STATES[m["state"]] if m["state"] < len(hp.STATES) else "?"
        d["fault_names"] = hp.fault_names(m["faults"])
        self.tel = d
        self.tel_times.append(time.monotonic())

    def send_command(self):
        now = time.monotonic()
        self.seq += 1
        c = dict(self.cmd)
        c.update(hp.header(hp.MSG_COMMAND, self.seq))
        fresh = now - self.motion_t < 0.5            # a silent source counts as "no motion", like the real bridge
        c["v_forward"], c["v_sideways"], c["yaw_rate"] = self.motion if fresh else (0.0, 0.0, 0.0)
        self.transport.sendto(hp.pack(hp.COMMAND, c), self.robot)
        self.cmd_times.append(now)

    # ---- the same topics the dashboard uses
    def handle(self, topic, data):
        if topic == "cmd_remote":
            self.motion = (data.get("v_forward", 0.0), data.get("v_sideways", 0.0), data.get("yaw_rate", 0.0))
            self.motion_t = time.monotonic()
        elif topic == "mode":
            if "armed" in data:
                self.cmd["armed"] = 1 if data["armed"] else 0
        elif topic == "estop":
            self.motion_t = 0.0
            self.cmd["action"] = hp.ACTIONS.index("stop")
            self.cmd["action_counter"] = (self.cmd["action_counter"] + 1) & 0xFF
            self.send_command()                       # a stop does not wait for the next tick

    def status(self):
        now = time.monotonic()
        rate = lambda q: sum(1 for t in q if now - t <= 2.0) / 2.0
        return {"link": "up" if self.tel and now - self.tel_times[-1] < 0.5 else "down",
                "telemetry_hz": rate(self.tel_times), "command_hz": rate(self.cmd_times)}


class Robot:
    """m2_sim as a subprocess plus the stand-in bridge; same interface as the real-bridge version in integration/."""

    def __init__(self, tmp, *sim_args):
        self.tmp, self.sim_args = tmp, sim_args

    async def __aenter__(self):
        self.port = free_udp_port()
        self.bridge = StandInBridge(self.port)
        loop = asyncio.get_running_loop()
        self.bt, _ = await loop.create_datagram_endpoint(lambda: self.bridge, local_addr=("127.0.0.1", 0))
        tport = self.bt.get_extra_info("sockname")[1]
        self.proc = subprocess.Popen([str(FW / "build" / "m2_sim"), "--port", str(self.port), "--tele-port", str(tport),
                                      *self.sim_args], stderr=subprocess.PIPE, text=True)
        self.ticker = asyncio.create_task(self._tick())
        await asyncio.sleep(0.5)
        return self

    async def _tick(self):
        while True:
            self.bridge.send_command()
            await asyncio.sleep(0.05)                 # 20 Hz

    async def send(self, topic, data):
        self.bridge.handle(topic, data)

    def last(self, topic):
        if topic == "status":
            return self.bridge.status()
        return self.bridge.tel if topic == "telemetry" else None

    async def until(self, pred, timeout=3.0, what=""):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            tel = self.last("telemetry")
            if tel and pred(tel):
                return time.monotonic() - t0
            await asyncio.sleep(0.01)
        raise AssertionError("timeout waiting for %s; last telemetry %s" % (what, {k: v for k, v in (self.last("telemetry") or {}).items() if k in ("state_name", "fault_names", "battery_state")}))

    async def __aexit__(self, *exc):
        self.ticker.cancel()
        self.bt.close()
        self.proc.kill()
        self.proc.wait()


def run(coro, timeout=60):
    return asyncio.run(asyncio.wait_for(coro, timeout))


def stand_q():
    import re
    txt = (M2 / "firmware" / "src" / "generated" / "hex_tables.h").read_text()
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
            assert max_dist(r.last("telemetry")["q_cmd"], ref) < 1e-4  # the stand pose of hex_tables.h

            # walk (the stub sweeps the femurs; the real gait comes from M4's library)
            worst, swing = 0.0, 0
            t0 = time.monotonic()
            while time.monotonic() - t0 < 1.5:
                await r.send("cmd_remote", {"v_forward": 0.04})
                await asyncio.sleep(0.05)
                tel = r.last("telemetry")
                swing |= tel["swing_mask"]
                worst = max(worst, max_dist(tel["q_cmd"], ref))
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
            await r.until(lambda t: "battery_warning" in t["fault_names"], 1.0, "battery_warning flag")  # same tick or the next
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
