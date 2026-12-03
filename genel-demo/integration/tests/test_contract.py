"""Cross-module contract test: M1, M2, M3, M4 and M5 must use the same enums, names and orders.

The shared definitions are interfaces/protocol.h and interfaces/conventions.md. Each module has its own copy of some of
them (M5 in Python, M2 in C++, M3 in perception, M4 in gait.py). This file reads every copy and checks that they agree,
so a change in one place that is not made in the others fails here. No hardware, no window.

Run:  python genel_demo.py test-contract      (or: python -m pytest tests/test_contract.py)
"""
import re
import sys
from pathlib import Path

import pytest
import yaml

GENEL = Path(__file__).resolve().parents[2]         # genel-demo/
REF = GENEL / "integration" / "reference"            # a pristine copy of main's interfaces/ and config/
M1, M2, M3, M4, M5 = (GENEL / ("m%d-demo" % i) for i in range(1, 6))
sys.path.insert(0, str(M5 / "laptop" / "common"))
sys.path.insert(0, str(M4 / "gait" / "python"))
sys.path.insert(0, str(M3 / "demo"))
sys.path.insert(0, str(M3))

import hexproto as hp  # noqa: E402

PROTOCOL_H = (REF / "interfaces" / "protocol.h").read_text()
CONVENTIONS = (REF / "interfaces" / "conventions.md").read_text()
FAULTS_H = (M2 / "firmware" / "src" / "safety" / "faults.h").read_text()
PINS_H = (M2 / "firmware" / "src" / "esp32" / "pins.h").read_text()
GEOMETRY = yaml.safe_load((M1 / "geometry" / "geometry.yaml").read_text())
CALIBRATION = yaml.safe_load((REF / "interfaces" / "calibration.yaml").read_text())


def c_enum(name, prefix):
    """Names (lower case, without prefix) of a C enum in protocol.h, in order."""
    body = re.search(r"enum %s[^{]*\{(.*?)\}" % name, PROTOCOL_H, re.S).group(1)
    body = re.sub(r"/\*.*?\*/", "", body, flags=re.S)
    return [m.lower() for m in re.findall(prefix + r"(\w+)", body)]


# ---------------------------------------------------------------- enums used on the wire

def test_gait_enum_same_in_c_and_python():
    assert c_enum("HexGait", "HEX_GAIT_") == hp.GAITS


def test_gait_enum_m4_names_are_a_prefix_of_the_wire_enum():
    import gait
    assert hp.GAITS[:len(gait.GAIT_NAMES)] == gait.GAIT_NAMES      # same names, same numbers (ripple is a target)


def test_action_and_state_enums():
    assert [a.replace("_", "") for a in c_enum("HexAction", "HEX_ACTION_")] == [a.replace("_", "") for a in hp.ACTIONS]
    assert c_enum("HexRobotState", "HEX_STATE_") == hp.STATES


def test_feature_bits():
    bits = {m.group(1).lower(): int(m.group(2)) for m in re.finditer(r"HEX_FEAT_(\w+)\s+\(1u << (\d+)\)", PROTOCOL_H)}
    assert bits == {"leveling": 0, "auto_self_right": 1, "tof_reflex": 2}
    assert (hp.FEAT_LEVELING, hp.FEAT_AUTO_SELF_RIGHT, hp.FEAT_TOF_REFLEX) == (1, 2, 4)


@pytest.mark.xfail(strict=True, reason="KNOWN DRIFT: M2 added bits 7-10 (imu_missing, power_missing, tof_missing, servo_driver); "
                   "M5's hexproto.FAULTS and protocol.h do not have them yet. Decision pending with M2 and M5. "
                   "When they are added, this test starts passing and strict=True makes you remove this mark.")
def test_fault_bits_same_in_m2_firmware_and_m5_dashboard():
    """M2 (faults.h) and M5 (hexproto.FAULTS) must name every bit the same, or the dashboard shows a bare number."""
    m2 = {int(m.group(2)): m.group(1).lower() for m in re.finditer(r"HEX_FAULT_(\w+)\s*=\s*1u << (\d+)", FAULTS_H)}
    assert m2 == hp.FAULTS


# ---------------------------------------------------------------- legs and tripods

def test_leg_order_same_everywhere():
    table = re.findall(r"^\|\s*(\d)\s*\|\s*(L\d|R\d)\s*\|", CONVENTIONS, re.M)
    assert [n for _, n in table] == hp.WIRE_LEGS == ["L1", "R1", "L2", "R2", "L3", "R3"]
    assert [int(i) for i, _ in table] == list(range(6))
    cal = [s["leg"] for s in CALIBRATION["servos"]]
    assert cal == [leg for leg in hp.WIRE_LEGS for _ in range(3)]                    # 3 joints per leg, wire order
    assert [s["joint"] for s in CALIBRATION["servos"]] == ["q1", "q2", "q3"] * 6
    assert [s["index"] for s in CALIBRATION["servos"]] == list(range(18))


def test_tripod_groups_same_in_conventions_and_geometry():
    conv = {g: set() for g in "AB"}
    for _, name, tri in re.findall(r"^\|\s*(\d)\s*\|\s*(L\d|R\d)\s*\|.*?\|.*?\|\s*([AB])\s*\|", CONVENTIONS, re.M):
        conv[tri].add(hp.GEOM_NAME[name])
    geo = {k: set(v) for k, v in GEOMETRY["tripod_groups"].items()}
    assert conv == geo == {"A": {"FL", "MR", "RL"}, "B": {"FR", "ML", "RR"}}


def test_leg_names_map_one_to_one():
    assert sorted(hp.GEOM_NAME.values()) == sorted(["FL", "FR", "ML", "MR", "RL", "RR"])
    assert hp.LEG_ORDER == [hp.GEOM_NAME[w] for w in hp.WIRE_LEGS]


def test_pca_boards_left_0x40_right_0x41():
    for s in CALIBRATION["servos"]:
        assert s["board"] == (0x40 if s["leg"].startswith("L") else 0x41)


# ---------------------------------------------------------------- sensors (M1 slots = M2 pins = M3 inputs)

def test_tof_slot_order_same_in_m1_m2_m3():
    names = [t["name"] for t in sorted(GEOMETRY["sensors"]["tof"]["units"], key=lambda t: t["slot"])]
    assert [t["slot"] for t in GEOMETRY["sensors"]["tof"]["units"]] == list(range(hp.NUM_TOF))
    # M2 pins.h comment: "slot order of manual 5.3: front_high, front_low, front_mid, left_front, ..."
    m2 = re.search(r"slot order of manual 5\.3:\s*([\w, ]+)\.", PINS_H).group(1).replace(" ", "").split(",")
    assert m2 == names
    # M3 keeps its sensors by slot index (no names): slot i must sit where M1 put slot i.
    import m3_bridge
    units = sorted(GEOMETRY["sensors"]["tof"]["units"], key=lambda t: t["slot"])
    m3 = m3_bridge.make_pipeline().terrain.sensors
    assert len(m3) == len(units) == hp.NUM_TOF
    for slot, (u, s3) in enumerate(zip(units, m3)):
        assert (s3["x_m"], s3["y_m"]) == pytest.approx((u["pos"][0], u["pos"][1]), abs=1e-6), f"slot {slot} {u['name']}"


def test_protocol_constants_in_firmware_comms():
    comms = (M2 / "firmware" / "src" / "comms" / "comms.cpp").read_text()
    assert "protocol.h" in comms or "HEX_PROTOCOL_VERSION" in comms          # M2 includes the one shared header
    assert hp.VERSION == int(re.search(r"HEX_PROTOCOL_VERSION\s+(\d+)", PROTOCOL_H).group(1))
    assert (hp.PORT_COMMAND, hp.PORT_TELEMETRY) == (4210, 4211)


# ---------------------------------------------------------------- M3 -> M4/M5: the perception message

PERCEPTION_AHEAD_KINDS = {"clear", "go_around", "crawl_candidate", "climb_candidate", "ledge_candidate", "unknown"}


def test_m3_ahead_kinds_are_the_agreed_set():
    terrain = (M3 / "laptop" / "perception" / "terrain.py").read_text()
    kinds = set(re.findall(r'ahead\["kind"\]\s*=\s*"(\w+)"', terrain)) | set(re.findall(r'"kind":\s*"(\w+)"', terrain))
    assert kinds <= PERCEPTION_AHEAD_KINDS, kinds - PERCEPTION_AHEAD_KINDS


def test_m3_output_has_the_fields_m4_and_m5_read():
    import m3_bridge
    pkt = m3_bridge.make_pipeline().process_packet(
        {"tof_mm": [800, 800, 800, 300, 300, 300, 300], "roll": 0.0, "pitch": 0.0, "upside_down": 0})
    assert pkt["topic"] == "perception"                       # the WebSocket topic name of protocol.md
    data = pkt["data"]
    assert {"ahead", "walls", "marker"} <= set(data), set(data)
    assert data["ahead"]["kind"] in PERCEPTION_AHEAD_KINDS
    assert {"left", "right"} <= set(data["walls"])


# ---------------------------------------------------------------- every module's own copy of the shared files

MODULES = {"m1": M1, "m2": M2, "m3": M3, "m4": M4, "m5": M5}


def same(a, b):
    return a.read_bytes() == b.read_bytes()


@pytest.mark.parametrize("name", MODULES)
def test_interfaces_and_config_copies_equal_the_reference(name):
    """Each module folder carries its own copy of interfaces/ and config/ so that it runs alone. They must never drift."""
    root = MODULES[name]
    checked = 0
    for sub in ("interfaces", "config"):
        for f in sorted((root / sub).glob("*")) if (root / sub).is_dir() else []:
            if f.name == "perception.yaml":
                continue                                  # M3's own file (not in main): m3-demo/config/perception.yaml is the source
            ref = REF / sub / f.name
            assert ref.exists(), f"{name}/{sub}/{f.name} is not in the reference copy"
            assert same(f, ref), f"{name}/{sub}/{f.name} differs from the reference copy"
            checked += 1
    assert checked > 0 or name == "m4"          # m4 keeps only config/ and no interfaces/


def test_geometry_yaml_copies_are_the_same_file():
    m1 = M1 / "geometry" / "geometry.yaml"
    for other in (M2 / "geometry" / "geometry.yaml", M3 / "geometry" / "geometry.yaml",
                  M4 / "gait" / "geometry.yaml", M5 / "geometry" / "geometry.yaml"):
        assert same(other, m1), f"{other.relative_to(GENEL)} differs from M1's geometry.yaml"


def test_python_mirror_of_the_protocol_is_the_same_in_m2_and_m5():
    assert same(M2 / "laptop" / "common" / "hexproto.py", M5 / "laptop" / "common" / "hexproto.py")


def test_orientation_header_is_the_same_in_m2_and_m3():
    assert same(M2 / "firmware" / "src" / "estimation" / "orientation.h", M3 / "firmware" / "src" / "estimation" / "orientation.h")
    assert same(M3 / "demo" / "esp32" / "imu_tilt" / "orientation.h", M3 / "firmware" / "src" / "estimation" / "orientation.h")


def test_m1_models_are_the_same_in_m1_and_m5():
    for rel in ("models/hexplorer.urdf", "models/hexplorer.xml", "data/ik_test_vectors.csv"):
        assert same(M1 / "geometry" / rel, M5 / "geometry" / rel), rel


def test_m5_gait_copy_is_the_same_as_m4s():
    """M5 carries the few M4 files its kinematic robot needs (m5-demo/gait/). They must stay identical to M4's."""
    copied = [f for f in (M5 / "gait").rglob("*") if f.is_file() and "build" not in f.parts and f.suffix != ".md" and "__pycache__" not in f.parts]
    assert len(copied) >= 6
    for f in copied:
        assert same(f, M4 / "gait" / f.relative_to(M5 / "gait")), f"m5-demo/gait/{f.relative_to(M5 / 'gait')} differs from M4's"


def test_m1_zero_pose_table_uses_the_same_boards_and_channels_as_m2_firmware():
    """M1's zero-pose sketch and M2's firmware must drive the same PCA9685 board and channel for every servo."""
    m2 = (M2 / "firmware" / "src" / "generated" / "hex_tables.h").read_text()
    m2_rows = re.findall(r"\{(\d), (\d+), [-0-9.e]+f, (-?\d+), \d+, \d+\},\s*// (\d+) (L\d|R\d) q(\d)", m2)
    m1 = (M1 / "demo" / "esp32" / "zero_pose" / "zero_pose_table.h").read_text()
    m1_rows = re.findall(r"\{(\d), (\d+), [-0-9.e]+f, \d+, \d+, \d+, [-0-9.e]+f, [-0-9.e]+f\},\s*//\s*(\d+) (L\d|R\d) (q\d)", m1)
    assert len(m2_rows) == len(m1_rows) == 18
    for a, b in zip(m2_rows, m1_rows):
        assert (a[0], a[1], a[3], a[4]) == (b[0], b[1], b[2], b[3]), (a, b)
