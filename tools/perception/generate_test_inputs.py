"""Generate synthetic inputs (ArUco PNGs, protocol JSONL, IMU hybrid JSONL, MuJoCo CSV) for M3."""
import argparse
import csv
import json
from math import sin
from pathlib import Path

import cv2
import numpy as np


def write_marker_image(path, marker_id, *, dictionary_name="DICT_4X4_50", size=(320, 240), marker_px=80):
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary_name))
    marker = cv2.aruco.generateImageMarker(dictionary, marker_id, marker_px)
    width, height = size
    frame = np.full((height, width), 255, dtype=np.uint8)
    x0 = (width - marker_px) // 2
    y0 = (height - marker_px) // 2
    frame[y0 : y0 + marker_px, x0 : x0 + marker_px] = marker
    cv2.imwrite(str(path), frame)


def generate_all(out_dir):
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)

    marker7 = out / "marker_id7.png"
    marker8 = out / "marker_id8.png"
    write_marker_image(marker7, 7)
    write_marker_image(marker8, 8)

    floor = 0.15 / sin(0.60)
    protocol_packets = [
        {
            "topic": "telemetry",
            "data": {
                "tof_mm": [1500, 1500, int(round(floor * 1000)), 250, 250, 270, 270],
                "roll": 0.0,
                "pitch": 0.0,
                "upside_down": 0,
            },
        },
        {
            "topic": "telemetry",
            "data": {
                "tof_mm": [1500, 120, 177, 250, 250, 270, 270],
                "roll": 0.0,
                "pitch": 0.0,
                "upside_down": 0,
            },
        },
        {
            "topic": "telemetry",
            "data": {
                "tof_mm": [200, 0xFFFF, int(round(floor * 1000)), 250, 250, 270, 270],
                "roll": 0.0,
                "pitch": 0.0,
                "upside_down": 0,
            },
        },
        {
            "topic": "telemetry",
            "data": {
                "tof_mm": [1500, 1500, int(round(floor * 1000)), 250, 250, 270, 270],
                "roll": 3.14159,
                "pitch": 0.0,
                "upside_down": 1,
            },
        },
    ]
    with (out / "telemetry_protocol.jsonl").open("w", encoding="utf-8") as f:
        for pkt in protocol_packets:
            f.write(json.dumps(pkt) + "\n")

    hybrid_packets = [
        {
            "topic": "telemetry",
            "data": {
                "tof_m": ["out_of_range", "out_of_range", floor, 0.25, 0.25, 0.27, 0.27],
                "imu": {"ax": 0.0, "ay": 0.0, "az": 9.81, "gx": 0.0, "gy": 0.0, "gz": 0.0, "dt": 0.02},
                "image_path": str(marker7),
            },
        },
        {
            "topic": "telemetry",
            "data": {
                "tof_m": ["out_of_range", 0.12, 0.177, 0.25, 0.25, 0.27, 0.27],
                "imu": {"ax": 0.0, "ay": 0.0, "az": 9.81, "gx": 0.0, "gy": 0.0, "gz": 0.0, "dt": 0.02},
                "image_path": str(marker8),
            },
        },
        {
            "topic": "telemetry",
            "data": {
                "tof_m": [0.20, "out_of_range", floor, 0.25, 0.25, 0.27, 0.27],
                "imu": {"ax": 0.0, "ay": 0.0, "az": -9.81, "gx": 0.0, "gy": 0.0, "gz": 0.0, "dt": 0.02},
                "reset": True,
            },
        },
    ]
    with (out / "telemetry_imu_hybrid.jsonl").open("w", encoding="utf-8") as f:
        for pkt in hybrid_packets:
            f.write(json.dumps(pkt) + "\n")

    mujoco_cols = [
        "t",
        "x",
        "y",
        "z",
        "qw",
        "qx",
        "qy",
        "qz",
        "tof0_front_high",
        "tof1_front_low",
        "tof2_front_angled",
        "tof3_left_front",
        "tof4_left_rear",
        "tof5_right_front",
        "tof6_right_rear",
    ]
    mujoco_rows = [
        [0.00, 0.0, 0.0, 0.077, 1.0, 0.0, 0.0, 0.0, -1.0, -1.0, 0.1932, 0.25, 0.25, 0.27, 0.27],
        [0.01, 0.01, 0.0, 0.077, 1.0, 0.0, 0.0, 0.0, -1.0, 0.12, 0.140, 0.25, 0.25, 0.27, 0.27],
        [0.02, 0.02, 0.0, 0.077, 0.0, 1.0, 0.0, 0.0, -1.0, 0.12, 0.140, 0.25, 0.25, 0.27, 0.27],
    ]
    with (out / "mujoco_sample.csv").open("w", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(mujoco_cols)
        writer.writerows(mujoco_rows)

    return out


def main():
    parser = argparse.ArgumentParser(description="Generate synthetic M3 test inputs")
    parser.add_argument("--out-dir", required=True, help="Directory where synthetic test files are written")
    args = parser.parse_args()
    out = generate_all(args.out_dir)
    print(f"Generated synthetic M3 test inputs in {out}")


if __name__ == "__main__":
    main()
