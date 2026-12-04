"""Python mirror of interfaces/protocol.h (draft v0).

Little-endian, packed, no strings (protocol.md rule 4). Each message is a list of (field, struct code, count),
in the same order as the C struct. tests/test_protocol.py compiles a C++ probe of protocol.h and checks that
every field has the same offset and every struct the same size (rule 9), so the two cannot drift silently.
"""
import os
import socket
import struct
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]   # the module root: laptop/common/ -> laptop/ -> root (interfaces/, config/, geometry/ live there)


def udp_socket(host, port):
    """A bound, non-blocking UDP socket for asyncio's create_datagram_endpoint(sock=...).

    Windows only: sending to a port where nobody listens (e.g. the bridge starts before the robot) makes the
    next receive fail with WSAECONNRESET (10054), and asyncio then stops reading the socket for good. Linux and
    macOS just drop the ICMP error. SIO_UDP_CONNRESET = FALSE turns that Windows behaviour off.
    """
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    if os.name == "nt":
        import ctypes
        from ctypes import wintypes
        flag, ret = wintypes.BOOL(False), wintypes.DWORD()
        ctypes.WinDLL("ws2_32").WSAIoctl(ctypes.c_size_t(s.fileno()), wintypes.DWORD(0x9800000C),  # SIO_UDP_CONNRESET
                                         ctypes.byref(flag), ctypes.sizeof(flag), None, 0, ctypes.byref(ret),
                                         None, None)
    s.bind((host, port))
    s.setblocking(False)
    return s

VERSION = 0
MAGIC = 0x4858  # "HX"
PORT_COMMAND = 4210
PORT_TELEMETRY = 4211
NUM_LEGS, NUM_JOINTS, NUM_TOF = 6, 18, 7

MSG_COMMAND, MSG_TELEMETRY, MSG_CALIBRATION = 1, 2, 3
MODE_REMOTE, MODE_AUTONOMOUS = 0, 1
GAITS = ["tripod", "wave", "ripple"]
ACTIONS = ["none", "stand", "sit", "crouch", "self_right", "stop", "climb"]
STATES = ["boot", "idle", "armed", "active", "fault", "estop"]
FEAT_LEVELING, FEAT_AUTO_SELF_RIGHT, FEAT_TOF_REFLEX = 1, 2, 4
TOF_INVALID = 0xFFFF

# Fault bits. protocol.h says "defined by M2"; these are the M5 demo's proposal, to be agreed.
FAULTS = {0: "comm_lost", 1: "joint_limit", 2: "battery_warning", 3: "battery_cutoff", 4: "estop", 5: "ik_unreachable",
          6: "limited"}  # 6: the robot made a step smaller than asked, to stay inside the joint limits

# Leg index on the wire = interfaces/conventions.md section 2 (also calibration.yaml and protocol.h "L1 q1..q3, R1, ..."):
# 0 L1, 1 R1, 2 L2, 3 R2, 4 L3, 5 R3. geometry.yaml and the URDF name the same legs FL, FR, ML, MR, RL, RR (and list
# them in another order), so every array on the wire (q_cmd, foot_pos, swing_mask bits) is in this order.
WIRE_LEGS = ["L1", "R1", "L2", "R2", "L3", "R3"]
GEOM_NAME = {"L1": "FL", "R1": "FR", "L2": "ML", "R2": "MR", "L3": "RL", "R3": "RR"}
LEG_ORDER = [GEOM_NAME[w] for w in WIRE_LEGS]          # geometry / URDF names, in wire order
LEG_LABELS = [f"{w} ({GEOM_NAME[w]})" for w in WIRE_LEGS]
JOINT_NAMES = [f"{leg}_{j}" for leg in LEG_ORDER for j in ("coxa", "femur", "tibia")]  # URDF joint names

HEADER = [("magic", "H", 1), ("version", "B", 1), ("type", "B", 1), ("seq", "I", 1)]

COMMAND = HEADER + [
    ("mode", "B", 1), ("armed", "B", 1),
    ("v_forward", "f", 1), ("v_sideways", "f", 1), ("yaw_rate", "f", 1),
    ("gait", "B", 1), ("step_height", "f", 1), ("step_length", "f", 1), ("speed", "f", 1), ("body_height", "f", 1),
    ("action", "B", 1), ("action_counter", "B", 1), ("action_arg", "f", 1), ("features", "B", 1),
]

TELEMETRY = HEADER + [
    ("t_ms", "I", 1), ("state", "B", 1), ("faults", "I", 1), ("last_cmd_seq", "I", 1),
    ("q_cmd", "f", NUM_JOINTS), ("foot_pos", "f", NUM_LEGS * 3),
    ("roll", "f", 1), ("pitch", "f", 1), ("yaw", "f", 1), ("upside_down", "B", 1),
    ("tof_mm", "H", NUM_TOF),
    ("bus_voltage", "f", 1), ("current", "f", 1), ("power", "f", 1), ("energy", "f", 1), ("battery_state", "B", 1),
    ("gait_phase", "f", 1), ("swing_mask", "B", 1), ("loop_time_us", "H", 1),
]

CALIBRATION = HEADER + [("servo", "B", 1), ("raw_angle", "f", 1)]

LAYOUTS = {"HexHeader": HEADER, "HexCommand": COMMAND, "HexTelemetry": TELEMETRY, "HexCalibration": CALIBRATION}
TYPES = {MSG_COMMAND: COMMAND, MSG_TELEMETRY: TELEMETRY, MSG_CALIBRATION: CALIBRATION}


def _fmt(layout):
    return "<" + "".join(f"{n}{c}" if n > 1 else c for _, c, n in layout)


_STRUCTS = {id(l): struct.Struct(_fmt(l)) for l in LAYOUTS.values()}


def size(layout):
    return _STRUCTS[id(layout)].size


def offsets(layout):
    """Byte offset of each field, as offsetof() gives it for the packed C struct."""
    out, pos = {}, 0
    for name, code, n in layout:
        out[name] = pos
        pos += struct.calcsize("<" + code) * n
    return out


def pack(layout, msg):
    vals = []
    for name, _, n in layout:
        v = msg[name]
        if n > 1:
            v = list(v)
            if len(v) != n:
                raise ValueError(f"{name}: expected {n} values, got {len(v)}")
            vals.extend(v)
        else:
            vals.append(v)
    return _STRUCTS[id(layout)].pack(*vals)


def unpack(layout, data):
    vals = _STRUCTS[id(layout)].unpack(data)
    out, i = {}, 0
    for name, _, n in layout:
        if n > 1:
            out[name] = list(vals[i:i + n])
        else:
            out[name] = vals[i]
        i += n
    return out


def header(msg_type, seq):
    return {"magic": MAGIC, "version": VERSION, "type": msg_type, "seq": seq & 0xFFFFFFFF}


def decode(data):
    """Return (type, message) or (None, reason). Wrong magic, version, type or length is dropped (rule 3)."""
    if len(data) < size(HEADER):
        return None, "short"
    h = unpack(HEADER, data[:size(HEADER)])
    if h["magic"] != MAGIC:
        return None, "magic"
    if h["version"] != VERSION:
        return None, "version"
    layout = TYPES.get(h["type"])
    if layout is None:
        return None, "type"
    if len(data) != size(layout):
        return None, "length"
    return h["type"], unpack(layout, data)


def default_command(seq=0):
    c = header(MSG_COMMAND, seq)
    p = gait_param_config()
    c.update(mode=MODE_REMOTE, armed=0, v_forward=0.0, v_sideways=0.0, yaw_rate=0.0,
             gait=GAITS.index(p["gait_type"]["default"]), step_height=p["step_height"]["default"],
             step_length=p["step_length"]["default"], speed=p["speed"]["default"],
             body_height=p["body_height"]["default"], action=0, action_counter=0, action_arg=0.0,
             features=FEAT_LEVELING)
    return c


def load_yaml(rel):
    with open(REPO / rel, encoding="utf-8") as f:
        return yaml.safe_load(f)


def geometry():
    """M1's geometry.yaml on main (geometry/geometry.yaml). interfaces/geometry.yaml is the older v0 placeholder."""
    return load_yaml("geometry/geometry.yaml")


def zero_pose_femur_height(geom):
    """Femur axis above the floor in the zero pose (femur horizontal, tibia straight down): the tibia length.

    conventions.md 4: the zero pose is the default stand and H is defined in it; protocol.h: body_height is an
    offset from the zero-pose height. So femur height = this + body_height (clamped to the yaml's range)."""
    return geom["leg_chain"]["tibia_length"]["value"]


def standing_height(geom):
    """Body origin (top of the top plate) above the floor in the zero pose = H of conventions.md 4."""
    return zero_pose_femur_height(geom) - geom["leg_chain"]["femur_axis_offset_z"]["value"]


def gait_param_config():
    return load_yaml("config/gait_params.yaml")


def network_config():
    return load_yaml("config/network.yaml")


def battery_config():
    return load_yaml("config/battery.yaml")


def fault_names(mask):
    return [name for bit, name in FAULTS.items() if mask & (1 << bit)]