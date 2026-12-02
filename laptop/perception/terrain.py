"""Perception from the seven ToF slots in Design Manual §5.3."""
from collections import deque
from math import atan2, cos, hypot, isfinite, radians, sin, tan
from statistics import median
import warnings


class Terrain:
    def __init__(self, geometry):
        self.H = float(geometry["H_m"])
        self.L = float(geometry["L_m"])
        self.sensors = geometry["tof"]
        self.tolerance = float(geometry["height_tolerance_m"])
        self.min_range_m = float(geometry.get("min_range_m", 0.0))
        self.max_range_m = float(geometry.get("max_range_m", 1.2))
        fov_full_deg = float(geometry.get("fov_full_deg", 25.0))
        strict_front_low = bool(geometry.get("strict_front_low", True))

        if (len(self.sensors) != 7 or not 0 < self.L < self.max_range_m or
                not 0 < self.tolerance < 0.3 * self.H or
                not 0 <= self.min_range_m < self.max_range_m or
                not 0 < fov_full_deg < 180):
            raise ValueError("Invalid standing geometry or height tolerance")
        self.cone_half_tan = tan(radians(fov_full_deg) / 2.0)

        front_low_z = float(self.sensors[1]["z_floor_m"])
        if front_low_z <= 0:
            raise ValueError("Front-low ToF must be above floor")
        if front_low_z >= 0.3 * self.H:
            msg = (
                f"Front-low ToF z_floor_m ({front_low_z:.4f} m) is not below "
                f"30% H ({0.3 * self.H:.4f} m); low steps may pass under its beam"
            )
            if strict_front_low:
                raise ValueError("Front-low ToF must be below 30% H")
            warnings.warn(msg, UserWarning, stacklevel=2)
        if not 0.52359 <= self.sensors[2]["down_rad"] <= 0.78541:
            raise ValueError("Front-middle ToF must aim 30–45° down")
        for front, rear in ((3, 4), (5, 6)):
            if self.sensors[front]["x_m"] <= self.sensors[rear]["x_m"]:
                raise ValueError("Side sensors must be ordered front, rear")
        self.reset()

    def reset(self):
        self.history = [deque(maxlen=3) for _ in self.sensors]

    def filter(self, samples):
        # null = invalid/missing. A validated no-return is represented separately.
        if len(samples) != 7:
            raise ValueError("Expected seven ToF slots")
        filtered = []
        for history, value in zip(self.history, samples):
            if value == "out_of_range":
                history.clear()
                filtered.append(float("inf"))
            elif (isinstance(value, (int, float)) and not isinstance(value, bool)
                  and isfinite(value)
                  and (value > 0 if self.min_range_m == 0.0 else value >= self.min_range_m)
                  and value <= self.max_range_m):
                history.append(value)
                filtered.append(median(history))
            else:
                history.clear()
                filtered.append(None)
        return filtered

    def wall(self, front, rear, ranges, sign):
        distances = ranges[front], ranges[rear]
        if not all(d is not None and isfinite(d) for d in distances):
            return None
        f, r = self.sensors[front], self.sensors[rear]
        dx = f["x_m"] - r["x_m"]
        yf = f["y_m"] + sign * distances[0]
        yr = r["y_m"] + sign * distances[1]
        dy = yf - yr
        return {
            "distance_m": abs(dx * yr - dy * r["x_m"]) / hypot(dx, dy),
            "angle_rad": atan2(dy, dx),
        }

    def update(self, samples, roll_rad, pitch_rad, upside_down):
        if upside_down:
            self.reset()
            return {"ahead": {"kind": "unknown"}, "walls": {"left": None, "right": None}}
        ranges = self.filter(samples)
        walls = {
            "left": self.wall(3, 4, ranges, 1),
            "right": self.wall(5, 6, ranges, -1),
        }
        high, low, down = ranges[:3]
        near_high = high is not None and high <= self.L
        near_low = low is not None and low <= self.L
        ahead = {"kind": "unknown", "distance_m": None, "height_m": None, "ledge": None}
        if near_high or near_low:
            ahead["distance_m"] = min(d for d in (high, low) if d is not None)
        # The downward ray is a centre-ray estimate. Use it only near level and at
        # standing height. Roll/pitch limit is a tuning parameter in the geometry.
        level_limit = self.sensors[2]["level_limit_rad"]
        if abs(roll_rad) <= level_limit and abs(pitch_rad) <= level_limit and down is not None:
            middle = self.sensors[2]
            angle = middle["down_rad"] + pitch_rad
            # Positive body pitch rotates its forward axis down.
            height = middle["z_floor_m"] - down * sin(angle)
            ahead["ledge"] = height < -self.tolerance and low is not None and not near_low
            if near_low and isfinite(down):
                hit_x = middle["x_m"] + down * cos(angle)
                riser_x = self.sensors[1]["x_m"] + low
                if height > self.tolerance and hit_x >= riser_x - self.tolerance:
                    ahead["height_m"] = height

        if near_high and near_low:
            ahead["kind"] = "go_around"
        elif near_high:
            clearance = self.sensors[0]["z_floor_m"] - high * self.cone_half_tan
            if low is not None and low > high and clearance >= 0.6 * self.H + self.tolerance:
                ahead["kind"] = "crawl_candidate"
            else:
                ahead["kind"] = "go_around"
        elif near_low:
            height = ahead["height_m"]
            if high is not None and high > self.L and height is not None and height <= 0.3 * self.H:
                ahead["kind"] = "climb_candidate"
            else:
                ahead["kind"] = "go_around"
        elif ahead["ledge"]:
            ahead["kind"] = "ledge_candidate"
        elif high is not None and low is not None:
            ahead["kind"] = "clear"
        return {"ahead": ahead, "walls": walls}
