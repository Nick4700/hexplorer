"""Unified standalone perception pipeline combining ToF terrain, IMU orientation, and ArUco vision."""
from .adapters import normalize_telemetry
from .orientation import OrientationEstimator
from .terrain import Terrain


def unknown_packet(marker=None, orientation=None):
    return {
        "topic": "perception",
        "data": {
            "ahead": {"kind": "unknown"},
            "walls": {"left": None, "right": None},
            "orientation": orientation,
            "marker": marker,
        },
    }


class PerceptionPipeline:
    """Single entry point to feed M3 inputs and obtain standardized perception packets."""

    def __init__(self, config, *, enable_vision=False, allow_resize=False):
        self.config = config
        self.terrain = Terrain(config)
        self.orientation = OrientationEstimator()
        self._marker_config = config.get("goal_marker")
        self._allow_resize = allow_resize
        self._marker_detector = None
        if enable_vision and self._marker_config is not None:
            self._ensure_detector()

    def _ensure_detector(self):
        if self._marker_detector is None:
            if self._marker_config is None:
                raise ValueError("Configuration has no 'goal_marker' section")
            from .vision import GoalMarker

            self._marker_detector = GoalMarker(self._marker_config, allow_resize=self._allow_resize)
        return self._marker_detector

    def reset(self):
        self.terrain.reset()
        self.orientation.reset()

    def detect_marker(self, *, frame=None, image_path=None):
        if frame is None and image_path is None:
            return None
        detector = self._ensure_detector()
        if frame is not None:
            return detector.detect(frame)
        return detector.detect_image(image_path)

    def step(
        self,
        tof_m=None,
        *,
        attitude=None,
        imu=None,
        frame=None,
        image_path=None,
        marker=None,
        stateless=False,
    ):
        if marker is None and (frame is not None or image_path is not None):
            marker = self.detect_marker(frame=frame, image_path=image_path)

        resolved_attitude = attitude
        if resolved_attitude is None and imu is not None:
            resolved_attitude = self.orientation.update(imu["accel"], imu["gyro"], imu["dt"])
            if resolved_attitude is None:
                self.terrain.reset()
                return unknown_packet(marker=marker, orientation=None)

        if tof_m is None:
            return unknown_packet(marker=marker, orientation=resolved_attitude)

        if resolved_attitude is None:
            raise ValueError("Missing orientation or IMU sample")

        if stateless:
            self.terrain.reset()

        result = self.terrain.update(
            tof_m,
            resolved_attitude["roll_rad"],
            resolved_attitude["pitch_rad"],
            resolved_attitude["upside_down"],
            warmup=1 if stateless else None,       # a stateless sample cannot wait for a full median window
        )
        result["orientation"] = resolved_attitude
        result["marker"] = marker
        return {"topic": "perception", "data": result}

    def process_packet(self, packet_or_data, *, frame=None, marker=None, stateless=False):
        if isinstance(packet_or_data, dict) and packet_or_data.get("reset") is True and not any(
            k in packet_or_data for k in ("tof_m", "tof_mm", "topic", "data")
        ):
            self.reset()
            return None

        normalized = normalize_telemetry(
            packet_or_data,
            max_range_m=self.terrain.max_range_m,
            strict_bool=False,
        )
        if normalized is None:
            return None
        if normalized["reset"]:
            self.reset()

        return self.step(
            normalized["tof_m"],
            attitude=normalized["attitude"],
            imu=normalized["imu"],
            frame=frame,
            image_path=normalized["image_path"] if frame is None else None,
            marker=marker,
            stateless=stateless,
        )