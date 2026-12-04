"""The bridge: the only gateway between the robot (UDP) and the laptop programs (WebSocket JSON). M5 S1 + S4.

    python bridge.py [--robot 127.0.0.1] [--no-record]

- One asyncio process holds the UDP socket and the WebSocket server (port 8765).
- Sends the full command state to the robot at a fixed 20 Hz (protocol rule 1), one-shot actions with a counter (rule 2).
- Arbitration (rule 8): in remote mode the motion comes from `cmd_remote`, in autonomous mode from `cmd_auto`.
  A source that has gone quiet for more than 0.5 s counts as "no motion". A stop always passes, from any source,
  in any mode, and is sent at once instead of waiting for the next tick.
- Publishes `telemetry` (decimated to the UI rate), `status` (link, rates, latency, recording) and relays `perception`.
- Records every UDP packet in and out with a timestamp to data/recordings/*.jsonl (S4); sim/replay.py plays it back.
- Also serves the dashboard and the URDF over HTTP on port 8000 (static files only, localhost by default).
"""
import argparse
import asyncio
import base64
import collections
import functools
import http.server
import json
import math
import sys
import threading
import time
from pathlib import Path

from websockets.asyncio.server import serve as ws_serve
from websockets.exceptions import ConnectionClosed

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "common"))   # laptop/common/hexproto.py
import hexproto as hp  # noqa: E402

STALE_S = 0.5
UI_DECIMATE = 2  # 50 Hz telemetry -> 25 Hz to the browser


class Recorder:
    def __init__(self, directory):
        self.path = None
        self.f = None
        self.count = 0
        if directory is not None:
            directory.mkdir(parents=True, exist_ok=True)
            self.path = directory / time.strftime("session-%Y%m%d-%H%M%S.jsonl")
            self.f = open(self.path, "w", encoding="utf-8")

    def log(self, kind, payload):
        if self.f is None:
            return
        if isinstance(payload, (bytes, bytearray)):
            rec = {"t": time.time(), "k": kind, "b64": base64.b64encode(payload).decode()}
        else:
            rec = {"t": time.time(), "k": kind, "json": payload}
        self.f.write(json.dumps(rec, separators=(",", ":")) + "\n")
        self.count += 1
        if self.count % 50 == 0:
            self.f.flush()

    def close(self):
        if self.f:
            self.f.close()


class Bridge(asyncio.DatagramProtocol):
    def __init__(self, robot_host="127.0.0.1", robot_port=hp.PORT_COMMAND, cmd_rate=20.0, recorder=None):
        self.robot = (robot_host, robot_port)
        self.cmd_rate = cmd_rate
        self.rec = recorder or Recorder(None)
        self.cfg = hp.gait_param_config()
        self.cmd = hp.default_command()
        self.seq = 0
        self.mode = "remote"
        self.armed = False
        self.sources = {"remote": {"v_forward": 0.0, "v_sideways": 0.0, "yaw_rate": 0.0, "t": 0.0},
                        "auto": {"v_forward": 0.0, "v_sideways": 0.0, "yaw_rate": 0.0, "t": 0.0}}
        self.clients = set()
        self.transport = None
        self.last_tel = None
        self.last_tel_t = None
        self.tel_times = collections.deque(maxlen=200)
        self.cmd_times = collections.deque(maxlen=100)
        self.sent_at = collections.OrderedDict()
        self.latency_ms = None
        self.tel_count = 0
        self.dropped = 0
        self.robot_addr = None
        self.last_action = "none"

    # ---------------- UDP

    def connection_made(self, transport):
        self.transport = transport

    def datagram_received(self, data, addr):
        self.rec.log("tel", data)
        kind, msg = hp.decode(data)
        if kind != hp.MSG_TELEMETRY:
            self.dropped += 1
            return
        now = time.monotonic()
        self.robot_addr = addr
        self.last_tel, self.last_tel_t = msg, now
        self.tel_times.append(now)
        sent = self.sent_at.pop(msg["last_cmd_seq"], None)
        if sent is not None:
            self.latency_ms = 0.8 * (self.latency_ms or (now - sent) * 1000) + 0.2 * (now - sent) * 1000
            while self.sent_at and next(iter(self.sent_at)) < msg["last_cmd_seq"]:
                self.sent_at.popitem(last=False)
        self.tel_count += 1
        if self.tel_count % UI_DECIMATE == 0:
            self.broadcast("telemetry", self.telemetry_json(msg))

    def telemetry_json(self, m):
        d = {k: v for k, v in m.items() if k not in ("magic", "version", "type")}
        d["state_name"] = hp.STATES[m["state"]] if m["state"] < len(hp.STATES) else "?"
        d["fault_names"] = hp.fault_names(m["faults"])
        d["tof_mm"] = [None if v == hp.TOF_INVALID else v for v in m["tof_mm"]]
        for k, v in d.items():
            if isinstance(v, float) and not math.isfinite(v):
                d[k] = None
        return d

    # ---------------- commands

    def active_motion(self, now):
        src = self.sources["remote" if self.mode == "remote" else "auto"]
        if now - src["t"] > STALE_S:
            return 0.0, 0.0, 0.0
        return src["v_forward"], src["v_sideways"], src["yaw_rate"]

    def build_command(self, now):
        self.seq += 1
        c = dict(self.cmd)
        c.update(hp.header(hp.MSG_COMMAND, self.seq))
        c["mode"] = hp.MODE_REMOTE if self.mode == "remote" else hp.MODE_AUTONOMOUS
        c["armed"] = 1 if self.armed else 0
        c["v_forward"], c["v_sideways"], c["yaw_rate"] = self.active_motion(now)
        return c

    def send_command(self):
        if self.transport is None:
            return
        now = time.monotonic()
        c = self.build_command(now)
        data = hp.pack(hp.COMMAND, c)
        self.transport.sendto(data, self.robot)
        self.rec.log("cmd", data)
        self.cmd_times.append(now)
        self.sent_at[c["seq"]] = now
        while len(self.sent_at) > 100:
            self.sent_at.popitem(last=False)

    def action(self, name, arg=0.0):
        if name not in hp.ACTIONS:
            return
        self.cmd["action"] = hp.ACTIONS.index(name)
        self.cmd["action_counter"] = (self.cmd["action_counter"] + 1) & 0xFF
        self.cmd["action_arg"] = float(arg)
        self.last_action = name
        if name == "stop":
            for s in self.sources.values():
                s.update(v_forward=0.0, v_sideways=0.0, yaw_rate=0.0, t=0.0)
        self.send_command()  # do not wait for the next tick

    def set_params(self, p):
        if "gait" in p and p["gait"] in hp.GAITS:
            self.cmd["gait"] = hp.GAITS.index(p["gait"])
        for k in ("step_height", "step_length", "speed", "body_height"):
            if k in p and p[k] is not None:
                v = float(p[k])
                if math.isfinite(v):
                    self.cmd[k] = min(max(v, self.cfg[k]["min"]), self.cfg[k]["max"])
        if "features" in p:
            self.cmd["features"] = int(p["features"]) & 0xFF

    def set_motion(self, source, d):
        s = self.sources[source]
        for k in ("v_forward", "v_sideways", "yaw_rate"):
            v = float(d.get(k, 0.0) or 0.0)
            s[k] = v if math.isfinite(v) else 0.0
        s["t"] = time.monotonic()

    def handle(self, topic, data, ws):
        self.rec.log("ws", {"topic": topic, "data": data})
        data = data or {}
        if data.get("action") == "stop" or topic == "estop":
            self.action("stop")  # a stop always passes, whoever sends it, in any mode
            return
        if topic == "cmd_remote":
            self.set_motion("remote", data)
        elif topic == "cmd_auto":
            self.set_motion("auto", data)
        elif topic == "params":
            self.set_params(data)
        elif topic == "mode":
            if data.get("mode") in ("remote", "autonomous"):
                if data["mode"] != self.mode:
                    self.mode = data["mode"]
                    # the new source starts from "no motion" until it speaks
                    self.sources["remote" if self.mode == "autonomous" else "auto"]["t"] = 0.0
            if "armed" in data:
                self.armed = bool(data["armed"])
            if data.get("action"):
                self.action(data["action"], data.get("action_arg", 0.0))
        elif topic == "perception":
            self.broadcast("perception", data, skip=ws)
        elif topic == "calibration":
            self.seq += 1
            m = hp.header(hp.MSG_CALIBRATION, self.seq)
            m.update(servo=int(data["servo"]), raw_angle=float(data["raw_angle"]))
            pkt = hp.pack(hp.CALIBRATION, m)
            self.transport.sendto(pkt, self.robot)
            self.rec.log("cal", pkt)

    # ---------------- WebSocket

    def broadcast(self, topic, data, skip=None):
        if not self.clients:
            return
        msg = json.dumps({"topic": topic, "data": data}, separators=(",", ":"))
        for ws in list(self.clients):
            if ws is skip:
                continue
            asyncio.ensure_future(self._send(ws, msg))

    async def _send(self, ws, msg):
        try:
            await ws.send(msg)
        except ConnectionClosed:
            self.clients.discard(ws)

    def config_message(self):
        net = hp.network_config()
        geom = hp.geometry()
        return {
            "gait_params": self.cfg, "leg_order": hp.LEG_ORDER, "joint_names": hp.JOINT_NAMES,
            "wire_legs": hp.WIRE_LEGS, "leg_labels": hp.LEG_LABELS,
            "states": hp.STATES, "faults": hp.FAULTS, "actions": hp.ACTIONS,
            "cam_stream": net["cam_stream"], "battery": hp.battery_config(),
            "geometry": {**{k: geom[k] for k in ("operating_envelope", "sensors", "leg_order", "legs", "body", "geometry_version")},
                         "standing_height": hp.standing_height(geom)},
            "params": self.params_json(),
        }

    def params_json(self):
        return {"gait": hp.GAITS[self.cmd["gait"]], **{k: self.cmd[k] for k in
                ("step_height", "step_length", "speed", "body_height")}}

    async def ws_handler(self, ws):
        self.clients.add(ws)
        try:
            await ws.send(json.dumps({"topic": "config", "data": self.config_message()}))
            async for raw in ws:
                try:
                    msg = json.loads(raw)
                    self.handle(msg.get("topic"), msg.get("data"), ws)
                except (ValueError, KeyError, TypeError) as e:
                    await ws.send(json.dumps({"topic": "error", "data": str(e)}))
        except ConnectionClosed:
            pass
        finally:
            self.clients.discard(ws)

    def status(self):
        now = time.monotonic()
        def rate(q, window=2.0):
            n = sum(1 for t in q if now - t <= window)
            return n / window
        age = None if self.last_tel_t is None else now - self.last_tel_t
        link = "waiting" if age is None else ("up" if age < STALE_S else "down")
        src = "remote" if self.mode == "remote" else "auto"
        return {
            "link": link, "telemetry_age_s": age, "telemetry_hz": rate(self.tel_times), "command_hz": rate(self.cmd_times),
            "latency_ms": self.latency_ms if link == "up" else None, "dropped": self.dropped,
            "mode": self.mode, "armed": self.armed, "active_source": src,
            "source_age_s": {k: (None if v["t"] == 0 else now - v["t"]) for k, v in self.sources.items()},
            "recording": str(self.rec.path.name) if self.rec.path else None, "recorded_packets": self.rec.count,
            "robot": f"{self.robot[0]}:{self.robot[1]}", "clients": len(self.clients), "params": self.params_json(),
            "last_action": self.last_action, "action_counter": self.cmd["action_counter"],
        }

    async def run_loops(self):
        async def cmd_loop():
            period, nxt = 1.0 / self.cmd_rate, time.monotonic()
            while True:
                self.send_command()
                nxt += period
                await asyncio.sleep(max(0.0, nxt - time.monotonic()))

        async def status_loop():
            while True:
                self.broadcast("status", self.status())
                await asyncio.sleep(0.25)

        await asyncio.gather(cmd_loop(), status_loop())


class _QuietHandler(http.server.SimpleHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        super().end_headers()


class _HTTPServer(http.server.ThreadingHTTPServer):
    # The default listen backlog is 5. Linux queues extra connections, Windows refuses them, so the 3D twin's
    # ~15 parallel mesh requests failed with ERR_CONNECTION_REFUSED on Windows.
    request_queue_size = 128
    daemon_threads = True


def start_http(port, host="127.0.0.1"):
    handler = functools.partial(_QuietHandler, directory=str(hp.REPO))
    httpd = _HTTPServer((host, port), handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    return httpd


async def start(robot_host="127.0.0.1", robot_port=hp.PORT_COMMAND, telemetry_port=hp.PORT_TELEMETRY,
                ws_port=8765, ws_host="127.0.0.1", record_dir=None, udp_host="0.0.0.0"):
    bridge = Bridge(robot_host, robot_port, recorder=Recorder(record_dir))
    loop = asyncio.get_running_loop()
    transport, _ = await loop.create_datagram_endpoint(lambda: bridge, sock=hp.udp_socket(udp_host, telemetry_port))
    server = await ws_serve(bridge.ws_handler, ws_host, ws_port)
    task = asyncio.create_task(bridge.run_loops())
    return bridge, transport, server, task


def main():
    net = hp.network_config()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot", default="127.0.0.1", help=f"robot address (real robot: {net['robot_host']})")
    ap.add_argument("--ws-port", type=int, default=net["websocket_port"])
    ap.add_argument("--http-port", type=int, default=8000)
    ap.add_argument("--host", default="127.0.0.1", help="interface for the WebSocket and HTTP servers")
    ap.add_argument("--no-record", action="store_true")
    a = ap.parse_args()
    rec_dir = None if a.no_record else hp.REPO / "data" / "recordings"

    async def go():
        bridge, _, server, task = await start(a.robot, net["command_port"], net["telemetry_port"], a.ws_port, a.host,
                                              rec_dir)
        start_http(a.http_port, a.host)
        print(f"bridge: UDP {net['telemetry_port']} <- robot, -> {a.robot}:{net['command_port']} at 20 Hz")
        print(f"bridge: WebSocket ws://{a.host}:{a.ws_port}, dashboard http://{a.host}:{a.http_port}/dashboard/")
        if bridge.rec.path:
            print(f"bridge: recording to {bridge.rec.path}")
        try:
            await task
        finally:
            bridge.rec.close()

    try:
        asyncio.run(go())
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()