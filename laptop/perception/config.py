"""Configuration loader supporting M3, M1 CAD v1, and draft interface geometry YAML files."""
from copy import deepcopy
from math import atan2, hypot, radians, tan
from pathlib import Path

import yaml


DEFAULT_OPTICAL_TO_BODY = [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]]


def _deep_merge(base, overrides):
    merged = deepcopy(base)
    for key, value in overrides.items():
        if isinstance(value, dict) and isinstance(merged.get(key), dict):
            merged[key] = _deep_merge(merged[key], value)
        else:
            merged[key] = deepcopy(value)
    return merged


def _default_goal_marker(camera_cfg=None):
    width, height = 320, 240
    fovy_deg = 50.0
    origin = [0.10, 0.0, 0.04]
    if isinstance(camera_cfg, dict):
        if "min_resolution" in camera_cfg:
            width, height = [int(v) for v in camera_cfg["min_resolution"]]
        if "fovy_deg" in camera_cfg:
            fovy_deg = float(camera_cfg["fovy_deg"])
        if "pos" in camera_cfg:
            origin = [float(v) for v in camera_cfg["pos"]]
    fy = (height / 2.0) / tan(radians(fovy_deg) / 2.0)
    fx = fy
    cx = width / 2.0
    cy = height / 2.0
    return {
        "id": 7,
        "dictionary": "DICT_4X4_50",
        "marker_side_m": 0.08,
        "image_size_px": [width, height],
        "intrinsics": [[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]],
        "distortion": [0.0, 0.0, 0.0, 0.0, 0.0],
        "optical_to_body_rotation": deepcopy(DEFAULT_OPTICAL_TO_BODY),
        "camera_origin_body_m": origin,
    }


def _from_m1_cad_v1(raw, overrides):
    body = raw["body"]
    sensors = raw["sensors"]
    tof_section = sensors["tof"]
    units = sorted(tof_section["units"], key=lambda item: int(item["slot"]))
    if len(units) != 7:
        raise ValueError(f"Expected 7 ToF units in M1 geometry, got {len(units)}")

    # Nominal body-origin height above floor from operating_envelope + leg_chain.
    if "standing_origin_z_m" in overrides:
        origin_z = float(overrides["standing_origin_z_m"])
    else:
        femur_h = float(raw["operating_envelope"]["nominal_femur_axis_height"]["value"])
        femur_offset_z = float(raw["leg_chain"]["femur_axis_offset_z"]["value"])
        origin_z = femur_h - femur_offset_z

    top_z = max(
        float(body.get("hip_servo_top_z", 0.0)),
        max(float(u["pos"][2]) for u in units),
    )
    h_m = float(overrides.get("H_m", origin_z + top_z))
    l_m = float(overrides.get("L_m", body["length_x"]))

    level_limit_rad = float(overrides.get("level_limit_rad", 0.05))
    tof_list = []
    for unit in units:
        slot = int(unit["slot"])
        px, py, pz = [float(v) for v in unit["pos"]]
        entry = {"x_m": px, "y_m": py, "z_floor_m": origin_z + pz}
        if slot == 2:
            dx, dy, dz = [float(v) for v in unit["dir"]]
            entry["down_rad"] = atan2(-dz, hypot(dx, dy))
            entry["level_limit_rad"] = level_limit_rad
        tof_list.append(entry)

    range_m = tof_section.get("range_m", [0.03, 1.2])
    is_placeholder = (
        sensors.get("status") == "placeholder"
        or tof_section.get("status") == "placeholder"
    )
    return {
        "H_m": h_m,
        "L_m": l_m,
        "standing_origin_z_m": origin_z,
        "height_tolerance_m": float(overrides.get("height_tolerance_m", min(0.006, 0.1 * h_m))),
        "fov_full_deg": float(tof_section.get("fov_full_deg", 25.0)),
        "min_range_m": float(range_m[0]),
        "max_range_m": float(range_m[1]),
        "strict_front_low": not is_placeholder,
        "tof": tof_list,
        "goal_marker": _default_goal_marker(sensors.get("camera")),
        "source_schema": "m1_cad_v1",
    }


def _from_interfaces_draft(raw, overrides):
    body = raw.get("body", {})
    ref = raw.get("reference", {})
    sensors = raw["sensors"]
    units = sorted(sensors["tof"], key=lambda item: int(item["slot"]))
    if len(units) != 7:
        raise ValueError(f"Expected 7 ToF slots in interfaces geometry, got {len(units)}")

    # Draft interfaces/geometry.yaml has body frame at coxa-joint height.
    origin_z = float(overrides.get("standing_origin_z_m", raw.get("links", {}).get("tibia", 0.12)))
    top_z = max(float(u["pos"][2]) for u in units)
    h_m = float(overrides.get("H_m", ref.get("H") or (origin_z + top_z)))
    l_m = float(overrides.get("L_m", ref.get("L") or body.get("length", 0.25)))
    level_limit_rad = float(overrides.get("level_limit_rad", 0.05))

    tof_list = []
    for unit in units:
        slot = int(unit["slot"])
        px, py, pz = [float(v) for v in unit["pos"]]
        entry = {"x_m": px, "y_m": py, "z_floor_m": origin_z + pz}
        if slot == 2:
            rpy = unit.get("rpy", [0.0, 0.6, 0.0])
            entry["down_rad"] = float(rpy[1])
            entry["level_limit_rad"] = level_limit_rad
        tof_list.append(entry)

    is_estimate = raw.get("status") in ("estimate", "placeholder")
    return {
        "H_m": h_m,
        "L_m": l_m,
        "standing_origin_z_m": origin_z,
        "height_tolerance_m": float(overrides.get("height_tolerance_m", min(0.006, 0.1 * h_m))),
        "fov_full_deg": 25.0,
        "min_range_m": 0.0,
        "max_range_m": 1.2,
        "strict_front_low": not is_estimate,
        "tof": tof_list,
        "goal_marker": _default_goal_marker(sensors.get("camera")),
        "source_schema": "interfaces_draft",
    }


def load_config(geometry_path, m3_config_path=None, *, strict_front_low=None):
    """Load an M3 perception config from M3 YAML, M1 geometry.yaml, or interfaces/geometry.yaml."""
    raw = yaml.safe_load(Path(geometry_path).read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
        raise ValueError(f"Expected YAML mapping in {geometry_path}")

    overrides = {}
    if m3_config_path is not None:
        raw_override = yaml.safe_load(Path(m3_config_path).read_text(encoding="utf-8"))
        if raw_override is not None:
            if not isinstance(raw_override, dict):
                raise ValueError(f"Expected YAML mapping in {m3_config_path}")
            overrides = raw_override.get("m3", raw_override)

    if "m3" in raw and isinstance(raw["m3"], dict):
        config = deepcopy(raw["m3"])
        config.setdefault("source_schema", "m3")
    elif (
        isinstance(raw.get("sensors"), dict)
        and isinstance(raw["sensors"].get("tof"), dict)
        and "units" in raw["sensors"]["tof"]
    ):
        config = _from_m1_cad_v1(raw, overrides)
    elif isinstance(raw.get("sensors"), dict) and isinstance(raw["sensors"].get("tof"), list):
        config = _from_interfaces_draft(raw, overrides)
    else:
        raise ValueError(f"Unrecognized geometry schema in {geometry_path}")

    if overrides:
        override_copy = deepcopy(overrides)
        if "tof" in override_copy and not isinstance(override_copy["tof"], list):
            override_copy.pop("tof")
        config = _deep_merge(config, override_copy)

    if strict_front_low is not None:
        config["strict_front_low"] = bool(strict_front_low)

    return config
