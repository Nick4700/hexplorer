import importlib.util
import json
from math import radians
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
import warnings

import cv2
import numpy as np

from laptop.perception.adapters import (
    iter_mujoco_csv,
    normalize_telemetry,
    quaternion_to_attitude,
)
from laptop.perception.config import load_config
from laptop.perception.orientation import OrientationEstimator
from laptop.perception.pipeline import PerceptionPipeline
from laptop.perception.terrain import Terrain


TESTS_DIR = Path(__file__).resolve().parent
REPO_ROOT = TESTS_DIR.parents[2]
_GEN_SPEC = importlib.util.spec_from_file_location(
    "generate_test_inputs", REPO_ROOT / "tools" / "perception" / "generate_test_inputs.py"
)
_GEN_MOD = importlib.util.module_from_spec(_GEN_SPEC)
_GEN_SPEC.loader.exec_module(_GEN_MOD)
generate_all = _GEN_MOD.generate_all
write_marker_image = _GEN_MOD.write_marker_image
EXAMPLE_GEOM = TESTS_DIR / "geometry.example.yaml"
M1_GEOM = REPO_ROOT / "geometry" / "geometry.yaml"
INTERFACES_GEOM = REPO_ROOT / "interfaces" / "geometry.yaml"
M3_DEFAULTS = REPO_ROOT / "config" / "perception.yaml"
IMU_CSV = TESTS_DIR / "imu.example.csv"
ORIENTATION_CLI = REPO_ROOT / "build" / "orientation_cli.exe"


class ConfigTests(unittest.TestCase):
    def test_load_example_m3_geometry(self):
        cfg = load_config(EXAMPLE_GEOM)
        self.assertEqual(cfg["source_schema"], "m3")
        terrain = Terrain(cfg)
        self.assertAlmostEqual(terrain.H, 0.25)
        self.assertAlmostEqual(terrain.L, 0.30)

    def test_load_m1_geometry_warns_by_default_and_strict_raises(self):
        if not M1_GEOM.is_file():
            self.skipTest("M1 geometry/geometry.yaml not present")
        cfg = load_config(M1_GEOM)
        self.assertEqual(cfg["source_schema"], "m1_cad_v1")
        self.assertFalse(cfg["strict_front_low"])
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            terrain = Terrain(cfg)
        self.assertTrue(any("Front-low ToF" in str(w.message) for w in caught))
        self.assertAlmostEqual(terrain.max_range_m, 1.2)

        strict_cfg = load_config(M1_GEOM, m3_config_path=M3_DEFAULTS, strict_front_low=True)
        with self.assertRaises(ValueError):
            Terrain(strict_cfg)

    def test_load_interfaces_draft_geometry(self):
        if not INTERFACES_GEOM.is_file():
            self.skipTest("interfaces/geometry.yaml not present")
        cfg = load_config(INTERFACES_GEOM)
        self.assertEqual(cfg["source_schema"], "interfaces_draft")
        with warnings.catch_warnings(record=True):
            warnings.simplefilter("always")
            terrain = Terrain(cfg)
        self.assertEqual(len(terrain.sensors), 7)


class AdapterTests(unittest.TestCase):
    def test_protocol_h_telemetry_normalization(self):
        pkt = {
            "topic": "telemetry",
            "data": {
                "tof_mm": [1500, 120, 0xFFFF, 250, 250, 270, 270],
                "roll": 0.0,
                "pitch": 0.1,
                "upside_down": 1,
            },
        }
        norm = normalize_telemetry(pkt)
        self.assertEqual(norm["tof_m"][0], "out_of_range")
        self.assertAlmostEqual(norm["tof_m"][1], 0.12)
        self.assertIsNone(norm["tof_m"][2])
        self.assertTrue(norm["attitude"]["upside_down"])
        self.assertAlmostEqual(norm["attitude"]["pitch_rad"], 0.1)

    def test_quaternion_to_attitude(self):
        upright = quaternion_to_attitude(1.0, 0.0, 0.0, 0.0)
        self.assertAlmostEqual(upright["roll_rad"], 0.0)
        self.assertAlmostEqual(upright["pitch_rad"], 0.0)
        self.assertFalse(upright["upside_down"])

        # +30 deg body pitch around +y: q = (cos(15 deg), 0, sin(15 deg), 0)
        half = radians(15.0)
        pitched = quaternion_to_attitude(np.cos(half), 0.0, np.sin(half), 0.0)
        self.assertAlmostEqual(pitched["pitch_rad"], radians(30.0), places=5)
        self.assertFalse(pitched["upside_down"])

        inverted = quaternion_to_attitude(0.0, 1.0, 0.0, 0.0)
        self.assertTrue(inverted["upside_down"])

    def test_iter_mujoco_csv(self):
        with TemporaryDirectory() as tmp:
            out = generate_all(tmp)
            rows = list(iter_mujoco_csv(out / "mujoco_sample.csv"))
        self.assertEqual(len(rows), 3)
        self.assertEqual(rows[0]["tof_m"][0], "out_of_range")
        self.assertFalse(rows[0]["attitude"]["upside_down"])
        self.assertTrue(rows[2]["attitude"]["upside_down"])


class OrientationParityTests(unittest.TestCase):
    def test_python_matches_cpp_orientation_cli(self):
        if not ORIENTATION_CLI.is_file():
            self.skipTest("Compiled orientation_cli.exe not found")
        proc = subprocess.run(
            [str(ORIENTATION_CLI), str(IMU_CSV)],
            capture_output=True,
            text=True,
            check=True,
        )
        cpp_rows = [json.loads(line) for line in proc.stdout.strip().splitlines() if line.strip()]

        est = OrientationEstimator()
        py_rows = []
        for raw in IMU_CSV.read_text(encoding="utf-8").splitlines():
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            if line.lower() == "reset":
                est.reset()
                continue
            if line[0].isalpha():
                continue
            vals = [float(x) for x in line.split(",")]
            res = est.update(vals[:3], vals[3:6], vals[6])
            py_rows.append(res)

        self.assertEqual(len(py_rows), len(cpp_rows))
        for idx, (py_res, cpp_res) in enumerate(zip(py_rows, cpp_rows)):
            with self.subTest(row=idx):
                self.assertEqual(py_res is not None, cpp_res["valid"])
                if py_res is not None:
                    self.assertEqual(py_res["upside_down"], cpp_res["upside_down"])
                    self.assertAlmostEqual(py_res["roll_rad"], cpp_res["roll_rad"], delta=1e-5)
                    self.assertAlmostEqual(py_res["pitch_rad"], cpp_res["pitch_rad"], delta=1e-5)


class PipelineAndCliTests(unittest.TestCase):
    def _run_cli(self, args, *, stdin_text=None):
        cmd = [sys.executable, "-m", "laptop.perception", *args]
        return subprocess.run(
            cmd,
            cwd=str(REPO_ROOT),
            input=stdin_text,
            capture_output=True,
            text=True,
            check=True,
        )

    def test_pipeline_with_imu_tof_and_resized_image(self):
        cfg = load_config(EXAMPLE_GEOM)
        pipe = PerceptionPipeline(cfg, enable_vision=True, allow_resize=True)
        with TemporaryDirectory() as tmp:
            img_path = Path(tmp) / "marker_640x480.png"
            write_marker_image(img_path, 7, size=(640, 480), marker_px=160)
            out = pipe.step(
                ["out_of_range", "out_of_range", 0.266, 0.25, 0.25, 0.27, 0.27],
                imu={"accel": (0.0, 0.0, 9.81), "gyro": (0.0, 0.0, 0.0), "dt": 0.02},
                image_path=img_path,
            )
            self.assertEqual(out["data"]["ahead"]["kind"], "clear")
            self.assertIsNotNone(out["data"]["marker"])
            self.assertEqual(out["data"]["marker"]["id"], 7)

            bad_imu = pipe.step(
                ["out_of_range", "out_of_range", 0.266, 0.25, 0.25, 0.27, 0.27],
                imu={"accel": (0.0, 0.0, 9.81), "gyro": (0.0, 0.0, 0.0), "dt": 0.0},
            )
            self.assertEqual(bad_imu["data"]["ahead"]["kind"], "unknown")
            self.assertIsNone(bad_imu["data"]["orientation"])

    def test_cli_once_stdin_replay_and_vision_only(self):
        with TemporaryDirectory() as tmp:
            out_dir = generate_all(tmp)
            marker7 = out_dir / "marker_id7.png"

            # 1) --once with ToF + image
            res_once = self._run_cli([
                "--geometry", str(EXAMPLE_GEOM),
                "--once",
                "--tof", "out_of_range,0.12,0.177,0.25,0.25,0.27,0.27",
                "--roll", "0",
                "--pitch", "0",
                "--image", str(marker7),
            ])
            once_json = json.loads(res_once.stdout.strip())
            self.assertEqual(once_json["data"]["ahead"]["kind"], "climb_candidate")
            self.assertEqual(once_json["data"]["marker"]["id"], 7)

            # 2) --stdin with valid, malformed, and reset lines
            stdin_payload = "\n".join([
                '{"tof_mm":[1500,1500,266,250,250,270,270],"roll":0,"pitch":0,"upside_down":0}',
                '{broken_json',
                'reset',
                '{"tof_m":[0.20,"out_of_range",0.266,0.25,0.25,0.27,0.27],"imu":{"ax":0,"ay":0,"az":9.81,"gx":0,"gy":0,"gz":0,"dt":0.02}}',
            ]) + "\n"
            res_stdin = self._run_cli([
                "--geometry", str(EXAMPLE_GEOM),
                "--stdin",
            ], stdin_text=stdin_payload)
            stdin_lines = [json.loads(line) for line in res_stdin.stdout.strip().splitlines()]
            self.assertEqual(len(stdin_lines), 3)
            self.assertEqual(stdin_lines[0]["data"]["ahead"]["kind"], "clear")
            self.assertEqual(stdin_lines[1]["data"]["ahead"]["kind"], "unknown")
            self.assertEqual(stdin_lines[2]["data"]["ahead"]["kind"], "crawl_candidate")

            # 3) --replay with hybrid IMU+ToF+image JSONL
            res_hybrid = self._run_cli([
                "--geometry", str(EXAMPLE_GEOM),
                "--replay", str(out_dir / "telemetry_imu_hybrid.jsonl"),
            ])
            hybrid_lines = [json.loads(line) for line in res_hybrid.stdout.strip().splitlines()]
            self.assertEqual(hybrid_lines[0]["data"]["ahead"]["kind"], "clear")
            self.assertEqual(hybrid_lines[0]["data"]["marker"]["id"], 7)
            self.assertEqual(hybrid_lines[1]["data"]["ahead"]["kind"], "climb_candidate")
            self.assertIsNone(hybrid_lines[1]["data"]["marker"])
            self.assertEqual(hybrid_lines[2]["data"]["ahead"]["kind"], "unknown")
            self.assertTrue(hybrid_lines[2]["data"]["orientation"]["upside_down"])

            # 4) --replay MuJoCo CSV against real M1 geometry.yaml
            if M1_GEOM.is_file():
                res_mujoco = self._run_cli([
                    "--geometry", str(M1_GEOM),
                    "--m3-config", str(M3_DEFAULTS),
                    "--replay", str(out_dir / "mujoco_sample.csv"),
                ])
                mj_lines = [json.loads(line) for line in res_mujoco.stdout.strip().splitlines()]
                self.assertEqual(len(mj_lines), 3)
                self.assertEqual(mj_lines[0]["data"]["ahead"]["kind"], "clear")
                self.assertEqual(mj_lines[2]["data"]["ahead"]["kind"], "unknown")

            # 5) --vision-only --image
            res_vis = self._run_cli([
                "--geometry", str(EXAMPLE_GEOM),
                "--vision-only",
                "--image", str(marker7),
            ])
            vis_json = json.loads(res_vis.stdout.strip())
            self.assertEqual(vis_json["data"]["marker"]["id"], 7)


if __name__ == "__main__":
    unittest.main()
