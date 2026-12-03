"""Python access to the C leg kinematics (build/libhexplorer_motion.so) and to geometry.yaml.

The math lives only in C (src/kinematics.c). Python just calls it.
"""
import ctypes
import math
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
HX_OK = 0
LIMIT_NAMES = {0: "ok", 1: "coxa", 2: "femur", 3: "tibia/table"}
DEFAULT_MARGIN = math.radians(5.0)


class Vec3(ctypes.Structure):
    _fields_ = [("x", ctypes.c_double), ("y", ctypes.c_double), ("z", ctypes.c_double)]


class Joints(ctypes.Structure):
    _fields_ = [("q1", ctypes.c_double), ("q2", ctypes.c_double), ("q3", ctypes.c_double)]


def _load_lib():
    path = ROOT / "build" / "libhexplorer_motion.so"
    if not path.exists():
        raise SystemExit("Missing %s. Build first: cmake -S . -B build && cmake --build build" % path)
    lib = ctypes.CDLL(str(path))
    lib.hx_leg_fk.argtypes = [ctypes.c_int, Joints, ctypes.POINTER(Vec3)]
    lib.hx_leg_ik.argtypes = [ctypes.c_int, Vec3, ctypes.POINTER(Joints)]
    lib.hx_check_limits.argtypes = [Joints, ctypes.c_double]
    lib.hx_body_to_leg.argtypes = [ctypes.c_int, Vec3, ctypes.POINTER(Vec3)]
    lib.hx_leg_to_body.argtypes = [ctypes.c_int, Vec3, ctypes.POINTER(Vec3)]
    return lib


_lib = _load_lib()

with open(ROOT / "geometry.yaml", encoding="utf-8") as _f:
    GEOMETRY = yaml.safe_load(_f)

LEG_ORDER = GEOMETRY["leg_order"]  # same order as the C leg indices


def leg_index(name):
    return LEG_ORDER.index(name)


def fk(leg, q1, q2, q3):
    """Foot (x, y, z) in the leg frame from joint angles. Returns None on error."""
    p = Vec3()
    if _lib.hx_leg_fk(leg, Joints(q1, q2, q3), ctypes.byref(p)) != HX_OK:
        return None
    return p.x, p.y, p.z


def ik(leg, x, y, z):
    """Joint angles (q1, q2, q3) for a foot position in the leg frame. None if unreachable."""
    q = Joints()
    if _lib.hx_leg_ik(leg, Vec3(x, y, z), ctypes.byref(q)) != HX_OK:
        return None
    return q.q1, q.q2, q.q3


def body_to_leg(leg, x, y, z=0.0):
    """Point in the body frame to the leg frame (C code)."""
    p = Vec3()
    if _lib.hx_body_to_leg(leg, Vec3(x, y, z), ctypes.byref(p)) != HX_OK:
        raise ValueError("bad leg")
    return p.x, p.y, p.z


def leg_to_body(leg, x, y, z=0.0):
    p = Vec3()
    if _lib.hx_leg_to_body(leg, Vec3(x, y, z), ctypes.byref(p)) != HX_OK:
        raise ValueError("bad leg")
    return p.x, p.y, p.z


def check_limits(q, margin=DEFAULT_MARGIN):
    """0 = ok, 1 = coxa, 2 = femur, 3 = tibia / coupled table."""
    return _lib.hx_check_limits(Joints(*q), margin)


def nominal_foot(leg_name, femur_height=None):
    """Standing foot position in the leg frame (nominal height and reach from the yaml).

    femur_height: height of the femur axis above ground in metres (default: nominal from the yaml).
    """
    g = GEOMETRY
    chain = g["leg_chain"]
    env = g["operating_envelope"]
    x = chain["femur_axis_offset_x"]["value"] + env["nominal_stance_reach"]["value"]
    y = g["legs"][leg_name]["foot_lateral_offset"]
    if femur_height is None:
        femur_height = env["nominal_femur_axis_height"]["value"]
    z = chain["femur_axis_offset_z"]["value"] - femur_height
    return x, y, z


def forward_dir_in_leg_frame(leg_name):
    """Unit vector (x, y) of the robot's forward direction, written in the leg frame."""
    yaw = GEOMETRY["legs"][leg_name]["yaw"]
    return math.cos(yaw), -math.sin(yaw)


def gait_defaults():
    """Default step height / length from the repo config (read only, outside m4-demo)."""
    cfg = ROOT.parent / "config" / "gait_params.yaml"
    with open(cfg, encoding="utf-8") as f:
        c = yaml.safe_load(f)
    return c["step_height"]["default"], c["step_length"]["default"]
