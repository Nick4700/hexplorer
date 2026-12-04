"""One source of truth (manual 6.1 rule 7): M5 uses M1's geometry.yaml on main, the same file M4 uses.

- M4's copy (m4-demo/geometry.yaml) must equal M1's file, otherwise the twin and the IK disagree.
- The URDF the twin loads must be the one generated from that yaml (M1's own --check).
- The dashboard has no hand-typed geometry: every number comes through the bridge's config message.
"""
import re
import subprocess
import sys
from pathlib import Path

import pytest

import hexproto as hp

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "sim"))
import virtual_robot as vr  # noqa: E402


def test_m4_uses_the_same_geometry_file():
    m4 = vr.find_m4_dir()
    if m4 is None:
        pytest.skip("m4-demo not found")
    assert vr.m4_geometry_matches(m4), "m4-demo/geometry.yaml differs from geometry/geometry.yaml"


def test_urdf_is_generated_from_current_geometry():
    tool = hp.REPO / "geometry" / "tools" / "gen_urdf.py"
    r = subprocess.run([sys.executable, str(tool), "--check"], capture_output=True, text=True)
    assert r.returncode == 0, "geometry/models/hexplorer.urdf is stale: run geometry/tools/generate_all.py\n" + r.stdout + r.stderr
    head = (hp.REPO / "geometry" / "models" / "hexplorer.urdf").read_text(encoding="utf-8")[:400]
    assert hp.geometry()["geometry_version"] in head


def test_urdf_has_every_wire_joint():
    """The twin applies q_cmd by joint name, so the URDF's own order does not matter, only the names."""
    urdf = (hp.REPO / "geometry" / "models" / "hexplorer.urdf").read_text(encoding="utf-8")
    names = re.findall(r'<joint name="(\w+)" type="revolute"', urdf)
    assert sorted(names) == sorted(hp.JOINT_NAMES)
    assert sorted(hp.geometry()["leg_order"]) == sorted(hp.LEG_ORDER)


def test_standing_height_is_zero_pose():
    """conventions.md 4: H is defined in the zero pose (femur horizontal, tibia down)."""
    g = hp.geometry()
    chain = g["leg_chain"]
    assert hp.standing_height(g) == pytest.approx(chain["tibia_length"]["value"] - chain["femur_axis_offset_z"]["value"])


def test_wire_leg_order_follows_conventions_and_calibration():
    """Leg indices on the wire come from interfaces/conventions.md (and calibration.yaml), not from geometry.yaml."""
    text = (hp.REPO / "interfaces" / "conventions.md").read_text(encoding="utf-8")
    rows = re.findall(r"^\|\s*(\d)\s*\|\s*([LR]\d)\s*\|\s*(Left|Right) (front|middle|rear)\s*\|\s*([+\u2212-]?\d+)\u00b0", text, re.M)
    assert [r[1] for r in sorted(rows)] == hp.WIRE_LEGS
    pos = {("Left", "front"): "FL", ("Left", "middle"): "ML", ("Left", "rear"): "RL",
           ("Right", "front"): "FR", ("Right", "middle"): "MR", ("Right", "rear"): "RR"}
    g = hp.geometry()
    for idx, wire, side, where, yaw in rows:
        name = pos[(side, where)]
        assert hp.GEOM_NAME[wire] == name
        yaw_conv = float(yaw.replace("\u2212", "-"))
        yaw_geom = g["legs"][name]["yaw_deg"]
        assert (yaw_conv > 0) == (yaw_geom > 0), name  # same side (corner yaw itself is M1's choice, 30..45 deg)
    cal = hp.load_yaml("interfaces/calibration.yaml")["servos"]
    assert [s["leg"] for s in cal[::3]] == hp.WIRE_LEGS
    # tripods agree: conventions A = {L1, R2, L3}
    assert sorted(hp.GEOM_NAME[w] for w in ("L1", "R2", "L3")) == sorted(g["tripod_groups"]["A"])


def test_no_hand_typed_geometry_in_m5_code():
    root = Path(__file__).resolve().parents[3]
    files = [root / f for f in ("laptop/bridge/bridge.py", "laptop/common/hexproto.py", "sim/virtual_robot.py", "dashboard/app.js", "dashboard/twin.js")]
    for f in files:
        text = f.read_text(encoding="utf-8")
        for number in ("0.0766", "0.0316", "0.036", "0.0538", "0.0895", "0.1016", "0.045"):
            assert number not in text, f"{f.name} hard-codes {number}; read it from geometry.yaml"