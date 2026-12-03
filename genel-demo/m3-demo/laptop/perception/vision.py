
"""Laptop-only ArUco pose estimation from ESP32-CAM images."""
from pathlib import Path

import cv2
import numpy as np


class GoalMarker:
    def __init__(self, config, *, allow_resize=None):
        self.marker_id = config["id"]
        self.image_size = tuple(config["image_size_px"])
        self.allow_resize = bool(config.get("allow_resize", False)) if allow_resize is None else bool(allow_resize)
        self.matrix = np.asarray(config["intrinsics"], dtype=float)
        self.distortion = np.asarray(config["distortion"], dtype=float)
        self.rotation = np.asarray(config["optical_to_body_rotation"], dtype=float)
        self.translation = np.asarray(config["camera_origin_body_m"], dtype=float)
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, config["dictionary"]))
        parameters = cv2.aruco.DetectorParameters()
        parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX      # corners to sub-pixel accuracy
        self.detector = cv2.aruco.ArucoDetector(dictionary, parameters)
        # A marker smaller than this (in pixels) or farther than this (camera distance) gives a position that can be
        # metres wrong: report "no marker" instead of a wrong one.
        self.min_marker_px = float(config.get("min_marker_px", 15.0))
        self.max_range_m = float(config.get("max_range_m", 1.8))
        half = config["marker_side_m"] / 2
        if not np.isfinite(half) or half <= 0:
            raise ValueError("Expected the measured marker side length in metres")
        self.corners = np.array([[-half, half, 0], [half, half, 0],
                                 [half, -half, 0], [-half, -half, 0]], dtype=float)

    def detect(self, frame):
        if frame.shape[1::-1] != self.image_size:
            if not self.allow_resize:
                raise ValueError("Camera frame does not match calibration resolution")
            frame = cv2.resize(frame, self.image_size, interpolation=cv2.INTER_AREA)
        corners, ids, _ = self.detector.detectMarkers(frame)
        if ids is None:
            return None
        for image_corners, marker_id in zip(corners, ids.flat):
            if marker_id != self.marker_id:
                continue
            pts = image_corners.reshape(4, 2)
            side_px = float(np.mean([np.linalg.norm(pts[k] - pts[(k + 1) % 4]) for k in range(4)]))
            if side_px < self.min_marker_px:
                continue
            ok, _, position = cv2.solvePnP(
                self.corners, image_corners.reshape(4, 2), self.matrix,
                self.distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if ok and np.isfinite(position).all() and 0 < position[2, 0] <= self.max_range_m:
                body_position = self.rotation @ position.ravel() + self.translation
                bx, by, bz = body_position.ravel()
                range_m = float(np.hypot(bx, by))
                bearing_rad = float(np.arctan2(by, bx))
                return {
                    "id": int(marker_id),
                    "position_body_m": [float(bx), float(by), float(bz)],
                    "bearing_rad": bearing_rad,
                    "range_m": range_m,
                }
        return None

    def detect_image(self, image_path):
        path = Path(image_path)
        if not path.is_file():
            raise FileNotFoundError(f"Image file not found: {path}")
        frame = cv2.imread(str(path))
        if frame is None:
            raise ValueError(f"Failed to decode image file: {path}")
        return self.detect(frame)