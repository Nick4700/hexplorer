"""Replay a recorded session as a fake robot (M5 S4): problems can be studied without the robot.

    python sim/replay.py                       # newest recording in data/recordings/
    python sim/replay.py path/to/session.jsonl --loop --speed 2

Sends the recorded telemetry packets to the bridge's UDP port with their original timing. It binds the robot's
command port too, so the bridge's commands land somewhere; they are ignored (a recording cannot react).
"""
import argparse
import asyncio
import base64
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "laptop" / "common"))
import hexproto as hp  # noqa: E402


def load(path):
    out = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            r = json.loads(line)
            if r.get("k") == "tel" and "b64" in r:
                out.append((r["t"], base64.b64decode(r["b64"])))
    return out


def newest_recording():
    files = sorted((hp.REPO / "data" / "recordings").glob("*.jsonl"))
    return files[-1] if files else None


async def play(packets, bridge=("127.0.0.1", hp.PORT_TELEMETRY), speed=1.0, loop_forever=False,
               cmd_port=hp.PORT_COMMAND):
    loop = asyncio.get_running_loop()
    transport, _ = await loop.create_datagram_endpoint(asyncio.DatagramProtocol,
                                                          sock=hp.udp_socket("127.0.0.1", cmd_port))
    sent = 0
    try:
        while True:
            t_rec0, t0 = packets[0][0], time.monotonic()
            for t_rec, data in packets:
                delay = (t_rec - t_rec0) / speed - (time.monotonic() - t0)
                if delay > 0:
                    await asyncio.sleep(delay)
                transport.sendto(data, bridge)
                sent += 1
            if not loop_forever:
                return sent
    finally:
        for _ in range(100):  # Windows (proactor) sends asynchronously: let the queue drain before closing
            if not transport.get_write_buffer_size():
                break
            await asyncio.sleep(0.005)
        transport.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("file", nargs="?")
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--loop", action="store_true")
    a = ap.parse_args()
    path = Path(a.file) if a.file else newest_recording()
    if path is None or not path.exists():
        raise SystemExit("no recording found; run the bridge first (it records to data/recordings/)")
    packets = load(path)
    if not packets:
        raise SystemExit(f"{path} has no telemetry packets")
    dur = packets[-1][0] - packets[0][0]
    print(f"replaying {path.name}: {len(packets)} telemetry packets, {dur:.1f} s, speed x{a.speed}")
    try:
        n = asyncio.run(play(packets, speed=a.speed, loop_forever=a.loop))
        print(f"done, {n} packets sent")
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()