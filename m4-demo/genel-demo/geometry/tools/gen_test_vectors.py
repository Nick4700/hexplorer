"""
Generate data/ik_test_vectors.csv from geometry.yaml + the Python reference IK, for unit tests of the
C++ motion library (M4, GoogleTest) and anything else that implements the kinematics.

Each row: leg, foot target in the BODY frame (x, y, z) [m], expected q_coxa, q_femur, q_tibia [rad],
status: ok (inside the coupled limits), not_allowed (reachable but outside them) or unreachable.
A correct implementation reproduces q to < 1e-6 rad for every row with status ok or not_allowed
(positions are rounded to 1e-9 m), and reports every "unreachable" row as unreachable.

  python3 tools/gen_test_vectors.py [--check]
"""
import os, sys, math
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
from gen_mjcf import load, LEGS
from hexplorer_kinematics import IKError

def build():
    G, hx = load()
    rows = ["leg,x,y,z,q_coxa,q_femur,q_tibia,status"]
    fmt = lambda v: "%.9f" % v
    for leg in LEGS:
        # a deterministic grid of joint angles -> foot positions (covers the allowed workspace)
        for qc in (-0.5, -0.2, 0.0, 0.3, 0.55):
            for qf in (-0.6, -0.2, 0.0, 0.2, 0.5, 0.9):
                for qt in (-0.8, -0.4, 0.0, 0.3, 0.6):
                    q = (qc, qf, qt)
                    ok, _ = hx.pose_allowed(leg, q)
                    p = hx.leg_fk(leg, q)
                    try:
                        q2 = hx.leg_ik(leg, p, check_limits=False)
                    except IKError:
                        continue
                    if max(abs(a - b) for a, b in zip(q, q2)) > 1e-9:
                        continue           # knee-down configuration: not produced by the knee-up IK, skip
                    rows.append(",".join([leg] + [fmt(v) for v in p] + [fmt(v) for v in q] + ["ok" if ok else "not_allowed"]))
        # unreachable targets
        for p in (hx.leg_to_body(leg, (0.25, 0.0, -0.05)), hx.leg_to_body(leg, (0.001, 0.0, -0.03))):
            rows.append(",".join([leg] + [fmt(v) for v in p] + ["nan", "nan", "nan", "unreachable"]))
    return "\n".join(rows) + "\n"

def outputs():
    return {os.path.join(ROOT, "data", "ik_test_vectors.csv"): build()}

if __name__ == "__main__":
    stale = []
    for path, text in outputs().items():
        if "--check" in sys.argv:
            if not os.path.exists(path) or open(path).read() != text:
                stale.append(path)
        else:
            os.makedirs(os.path.dirname(path), exist_ok=True); open(path, "w").write(text); print("wrote", os.path.relpath(path, ROOT), text.count("\n") - 1, "rows")
    if stale:
        print("OUT OF DATE:", *stale); sys.exit(1)
