"""Input adapters normalizing M3 JSON, protocol.h telemetry, and MuJoCo CSV into standard M3 inputs."""
import csv
from math import atan2, hypot, isfinite
from pathlib import Path


MUJOCO_TOF_COLUMNS = (
    "tof0_front_high",
    "tof1_front_low",
    "tof2_front_angled",
    "tof3_left_front",
    "tof4_left_rear",
    "tof5_right_front",
    "tof6_right_rear",
)


def _is_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _clean_zero(value):
    return 0.0 if value == 0.0 else float(value)


def quaternion_to_attitude(qw, qx, qy, qz, *, upside_down_prev=False):
    """Convert body-in-world quaternion (w, x, y, z) to M3 attitude matching orientation.h."""
    norm = hypot(hypot(qw, qx), hypot(qy, qz))
    if not isfinite(norm) or norm <= 0.0:
        raise ValueError("Invalid quaternion")
    w, x, y, z = qw / norm, qx / norm, qy / norm, qz / norm
    # World +z vector expressed in body frame: R(q)^T * [0, 0, 1]^T
    ux = 2.0 * (x * z - w * y)
    uy = 2.0 * (y * z + w * x)
    uz = 1.0 - 2.0 * (x * x + y * y)
    upside_down = uz < (-0.174 if upside_down_prev else -0.5)
    roll_rad = _clean_zero(atan2(uy, uz))
    pitch_rad = _clean_zero(atan2(-ux, hypot(uy, uz)))
    return {
        "roll_rad": roll_rad,
        "pitch_rad": pitch_rad,
        "upside_down": bool(upside_down),
    }


def parse_tof_token(value, *, max_range_m=1.2, negative_is_out_of_range=False):
    """Parse a single ToF sample in metres from JSON, CSV, or CLI token."""
    if value is None:
        return None
    if isinstance(value, str):
        token = value.strip().lower()
        if token in ("", "none", "null", "invalid", "nan"):
            return None
        if token in ("out_of_range", "oor", "far", "inf", "+inf"):
            return "out_of_range"
        value = float(token)
    if not _is_number(value):
        return None
    if value == float("inf"):
        return "out_of_range"
    if not isfinite(value):
        return None
    if negative_is_out_of_range and value < 0.0:
        return "out_of_range"
    if value > max_range_m:
        return "out_of_range"
    return float(value)


def normalize_tof_m(samples, *, max_range_m=1.2, negative_is_out_of_range=False):
    if not isinstance(samples, (list, tuple)) or len(samples) != 7:
        raise ValueError("Expected seven ToF readings")
    return [
        parse_tof_token(
            v,
            max_range_m=max_range_m,
            negative_is_out_of_range=negative_is_out_of_range,
        )
        for v in samples
    ]


def normalize_tof_mm(samples_mm, *, max_range_mm=1200):
    """Convert protocol.h uint16_t tof_mm[7] (0xFFFF = invalid) to M3 tof_m list."""
    if not isinstance(samples_mm, (list, tuple)) or len(samples_mm) != 7:
        raise ValueError("Expected seven tof_mm readings")
    out = []
    for raw in samples_mm:
        if raw is None or isinstance(raw, bool):
            out.append(None)
        elif isinstance(raw, str):
            out.append(parse_tof_token(raw, max_range_m=max_range_mm / 1000.0))
        elif _is_number(raw) and isfinite(raw):
            ival = int(raw)
            if ival <= 0 or ival >= 0xFFFF:
                out.append(None)
            elif ival > max_range_mm:
                out.append("out_of_range")
            else:
                out.append(float(ival) / 1000.0)
        else:
            out.append(None)
    return out


def _coerce_bool(value, *, strict=False):
    if isinstance(value, bool):
        return value
    if not strict and isinstance(value, int) and value in (0, 1):
        return bool(value)
    raise ValueError("Invalid boolean upside_down flag")


def normalize_attitude(data, *, strict_bool=False):
    """Extract validated attitude dict from M3 or protocol.h telemetry dict."""
    if "roll_rad" in data and "pitch_rad" in data:
        roll = data["roll_rad"]
        pitch = data["pitch_rad"]
    elif "roll" in data and "pitch" in data:
        roll = data["roll"]
        pitch = data["pitch"]
    else:
        return None

    if "upside_down" not in data:
        raise ValueError("Missing upside_down in orientation telemetry")
    inverted = _coerce_bool(data["upside_down"], strict=strict_bool)
    if not all(_is_number(angle) and isfinite(angle) for angle in (roll, pitch)):
        raise ValueError("Invalid orientation telemetry")
    return {
        "roll_rad": float(roll),
        "pitch_rad": float(pitch),
        "upside_down": inverted,
    }


def normalize_imu(raw_imu):
    """Normalize an IMU sample dictionary into {'accel': (ax,ay,az), 'gyro': (gx,gy,gz), 'dt': dt}."""
    if raw_imu is None:
        return None
    if not isinstance(raw_imu, dict):
        raise ValueError("IMU sample must be a mapping")
    if "accel" in raw_imu and "gyro" in raw_imu:
        accel = tuple(float(v) for v in raw_imu["accel"])
        gyro = tuple(float(v) for v in raw_imu["gyro"])
    else:
        accel = (float(raw_imu["ax"]), float(raw_imu["ay"]), float(raw_imu["az"]))
        gyro = (float(raw_imu["gx"]), float(raw_imu["gy"]), float(raw_imu["gz"]))
    if len(accel) != 3 or len(gyro) != 3:
        raise ValueError("IMU accel and gyro must each have 3 components")
    dt = float(raw_imu["dt"])
    return {"accel": accel, "gyro": gyro, "dt": dt}


def normalize_telemetry(packet_or_data, *, max_range_m=1.2, strict_bool=False):
    """Normalize M3 JSON, protocol.h JSON, or hybrid IMU+ToF dict into a standard frame dict."""
    if not isinstance(packet_or_data, dict):
        raise ValueError("Telemetry packet must be a JSON object")
    if "topic" in packet_or_data:
        if packet_or_data.get("topic") != "telemetry":
            return None
        data = packet_or_data["data"]
    else:
        data = packet_or_data

    if not isinstance(data, dict):
        raise ValueError("Telemetry data must be a JSON object")

    if "tof_m" in data:
        tof_m = normalize_tof_m(data["tof_m"], max_range_m=max_range_m)
    elif "tof_mm" in data:
        tof_m = normalize_tof_mm(data["tof_mm"], max_range_mm=int(round(max_range_m * 1000)))
    else:
        raise KeyError("Telemetry must contain 'tof_m' or 'tof_mm'")

    imu = normalize_imu(data.get("imu")) if "imu" in data else None
    attitude = None
    if any(k in data for k in ("roll_rad", "pitch_rad", "roll", "pitch")):
        attitude = normalize_attitude(data, strict_bool=strict_bool)
    elif all(k in data for k in ("qw", "qx", "qy", "qz")):
        attitude = quaternion_to_attitude(
            float(data["qw"]), float(data["qx"]), float(data["qy"]), float(data["qz"])
        )

    return {
        "tof_m": tof_m,
        "attitude": attitude,
        "imu": imu,
        "image_path": data.get("image_path"),
        "reset": bool(data.get("reset", False)),
    }


def iter_mujoco_csv(csv_path, *, max_range_m=1.2):
    """Yield normalized telemetry frames from geometry/python/demo_mujoco.py --csv output."""
    upside_down_prev = False
    with Path(csv_path).open(encoding="utf-8", newline="") as handle:
        reader = csv.DictReader(handle)
        if reader.fieldnames is None:
            return
        missing_tof = [col for col in MUJOCO_TOF_COLUMNS if col not in reader.fieldnames]
        if missing_tof:
            raise ValueError(f"MuJoCo CSV missing ToF columns: {missing_tof}")
        has_quat = all(col in reader.fieldnames for col in ("qw", "qx", "qy", "qz"))
        has_imu = all(col in reader.fieldnames for col in ("ax", "ay", "az", "gx", "gy", "gz"))
        prev_t = None

        for row in reader:
            tof_m = [
                parse_tof_token(
                    float(row[col]),
                    max_range_m=max_range_m,
                    negative_is_out_of_range=True,
                )
                for col in MUJOCO_TOF_COLUMNS
            ]
            attitude = None
            imu = None
            if has_quat:
                attitude = quaternion_to_attitude(
                    float(row["qw"]),
                    float(row["qx"]),
                    float(row["qy"]),
                    float(row["qz"]),
                    upside_down_prev=upside_down_prev,
                )
                upside_down_prev = attitude["upside_down"]
            if has_imu:
                t_now = float(row["t"]) if "t" in row and row["t"] else None
                dt = float(row["dt"]) if "dt" in row and row["dt"] else (
                    (t_now - prev_t) if (t_now is not None and prev_t is not None) else 0.01
                )
                prev_t = t_now
                imu = {
                    "accel": (float(row["ax"]), float(row["ay"]), float(row["az"])),
                    "gyro": (float(row["gx"]), float(row["gy"]), float(row["gz"])),
                    "dt": dt,
                }
            yield {
                "t": float(row["t"]) if "t" in row and row["t"] else None,
                "tof_m": tof_m,
                "attitude": attitude,
                "imu": imu,
                "image_path": None,
                "reset": False,
            }
