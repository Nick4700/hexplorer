import asyncio
import json
from math import atan2, sin
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Thread
from time import monotonic, sleep
import unittest

import cv2
import numpy as np
from websockets.asyncio.server import serve
import yaml

from laptop.perception.__main__ import CameraFeed, bridge_loop, perception
from laptop.perception.terrain import Terrain
from laptop.perception.vision import GoalMarker


DATA = yaml.safe_load((Path(__file__).resolve().parent / "geometry.example.yaml").read_text(encoding="utf-8"))["m3"]
FAR = "out_of_range"
FLOOR = 0.15 / sin(0.60)
CLEAR = [FAR, FAR, FLOOR, 0.25, 0.25, 0.27, 0.27]


class PerceptionTests(unittest.TestCase):
    def test_ahead(self):
        cases = [
            ([FAR, FAR, FLOOR], "clear"),
            ([0.30, 0.30, FLOOR], "go_around"),
            ([0.31, 0.31, FLOOR], "clear"),
            ([FAR, 0.12, (0.15 - 0.05) / sin(0.60)], "climb_candidate"),
            ([FAR, 0.08, (0.15 - 0.075) / sin(0.60)], "climb_candidate"),
            ([FAR, 0.08, (0.15 - 0.10) / sin(0.60)], "go_around"),
            ([0.20, FAR, FLOOR], "crawl_candidate"),
            ([0.20, None, FLOOR], "go_around"),
            ([FAR, FAR, FLOOR + 0.1], "ledge_candidate"),
            ([None, None, None], "unknown"),
        ]
        for readings, kind in cases:
            with self.subTest(kind=kind, readings=readings):
                terrain = Terrain(DATA)
                result = terrain.update(readings + CLEAR[3:], 0, 0, False)
                self.assertEqual(result["ahead"]["kind"], kind)

    def test_walls_filter_and_inversion(self):
        terrain = Terrain(DATA)
        samples = CLEAR[:3] + [0.29, 0.25, 0.29, 0.25]
        terrain.update(samples, 0, 0, False)
        terrain.update(samples, 0, 0, False)
        changed = [0.9, 0.25, 0.29, 0.25]
        walls = terrain.update(samples[:3] + changed, 0, 0, False)["walls"]
        self.assertAlmostEqual(walls["left"]["angle_rad"], atan2(0.04, 0.20))
        self.assertAlmostEqual(walls["right"]["angle_rad"], -atan2(0.04, 0.20))
        self.assertAlmostEqual(walls["left"]["distance_m"], 0.35 / np.hypot(1, 0.2))
        self.assertIsNone(terrain.update(CLEAR, 0, 0, True)["walls"]["left"])
        self.assertEqual(terrain.update(CLEAR, 0, 0, False)["walls"]["left"]["angle_rad"], 0)

    @staticmethod
    def marker_frame(marker_id):
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        marker = cv2.aruco.generateImageMarker(dictionary, marker_id, 80)
        frame = np.full((240, 320), 255, dtype=np.uint8)
        frame[80:160, 120:200] = marker
        return frame

    def test_aruco_pose_and_id(self):
        marker = GoalMarker(DATA["goal_marker"])
        result = marker.detect(self.marker_frame(7))
        self.assertEqual(result["id"], 7)
        np.testing.assert_allclose(result["position_body_m"], [0.40, 0, 0.04], atol=0.01)
        self.assertAlmostEqual(result["bearing_rad"], 0.0, delta=0.01)
        self.assertAlmostEqual(result["range_m"], 0.40, delta=0.01)
        self.assertIsNone(marker.detect(self.marker_frame(8)))

    def test_mjpeg_capture(self):
        with TemporaryDirectory() as folder:
            path = str(Path(folder) / "camera.avi")
            writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"MJPG"), 10, (320, 240))
            self.assertTrue(writer.isOpened())
            frame = cv2.cvtColor(self.marker_frame(7), cv2.COLOR_GRAY2BGR)
            # Keep the marker visible over enough frames to observe the result before EOF.
            for _ in range(150):
                writer.write(frame)
            writer.release()
            camera = CameraFeed(path, DATA["goal_marker"])
            worker = Thread(target=camera.run)
            worker.start()
            try:
                deadline = monotonic() + 4
                result = None
                while result is None and monotonic() < deadline:
                    result = camera.current()
                    sleep(0.005)
                self.assertIsNotNone(result)
                self.assertEqual(result["id"], 7)
            finally:
                camera.stop.set()
                worker.join(4)
            self.assertFalse(worker.is_alive())


class BridgeTests(unittest.IsolatedAsyncioTestCase):
    async def test_perception_topic_and_telemetry_timeout(self):
        received = asyncio.Queue()

        async def fake_bridge(connection):
            await connection.send(json.dumps({"topic": "telemetry", "data": {
                "tof_m": CLEAR, "roll_rad": 0, "pitch_rad": 0, "upside_down": False,
            }}))
            await received.put(json.loads(await connection.recv()))
            # Frequent status packets must not mask lost telemetry.
            for _ in range(6):
                await asyncio.sleep(0.2)
                await connection.send('{"topic":"status"}')
            await received.put(json.loads(await connection.recv()))

        class Camera:
            def current(self):
                return None

        async with serve(fake_bridge, "127.0.0.1", 0) as server:
            port = server.sockets[0].getsockname()[1]
            task = asyncio.create_task(bridge_loop(Terrain(DATA), f"ws://127.0.0.1:{port}", Camera()))
            try:
                first = await asyncio.wait_for(received.get(), 2)
                self.assertEqual(first["topic"], "perception")
                self.assertEqual(first["data"]["ahead"]["kind"], "clear")
                second = await asyncio.wait_for(received.get(), 2)
                self.assertEqual(second["data"]["ahead"]["kind"], "unknown")
            finally:
                task.cancel()
                with self.assertRaises(asyncio.CancelledError):
                    await task


if __name__ == "__main__":
    unittest.main()