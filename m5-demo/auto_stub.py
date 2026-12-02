"""Stand-in for M4's behavior program, only to show M5's mode switching end to end.

    python auto_stub.py

It is an ordinary laptop program: it connects to the bridge (never to the robot), reads `telemetry`, and sends
`cmd_auto` at 20 Hz: walk forward, turn left when the front ToF sees something closer than 0.25 m.
The bridge only forwards it while the dashboard is in autonomous mode. The real maze behavior is M4's.
"""
import argparse
import asyncio
import json

from websockets.asyncio.client import connect

FRONT_SLOTS = (0, 1)  # front_high, front_low (manual 5.3 slot order)


def decide(tof_mm, turning):
    """Return (v_forward, yaw_rate, turning). Hysteresis: start turning below 0.25 m, stop above 0.40 m."""
    front = [d for i, d in enumerate(tof_mm) if i in FRONT_SLOTS and d is not None]
    near = min(front) / 1000.0 if front else 9.0
    if turning:
        turning = near < 0.40
    else:
        turning = near < 0.25
    if turning:
        return 0.0, 0.35, True
    return 0.04, 0.0, False


async def run(url):
    async with connect(url) as ws:
        tof = [None] * 7
        turning = False

        async def reader():
            nonlocal tof
            async for raw in ws:
                m = json.loads(raw)
                if m["topic"] == "telemetry":
                    tof = m["data"]["tof_mm"]

        async def writer():
            nonlocal turning
            while True:
                v, w, turning = decide(tof, turning)
                await ws.send(json.dumps({"topic": "cmd_auto", "data": {"v_forward": v, "yaw_rate": w}}))
                await asyncio.sleep(0.05)

        await asyncio.gather(reader(), writer())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url", default="ws://127.0.0.1:8765")
    a = ap.parse_args()
    print(f"auto stub: sending cmd_auto to {a.url} (only used in autonomous mode)")
    try:
        asyncio.run(run(a.url))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
