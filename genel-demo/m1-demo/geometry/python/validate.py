"""
Consistency checks for the Hexplorer geometry package. Run after ANY change, and after every new geometry.yaml:
    python3 validate.py
Checks
  1. geometry.yaml loads; every generated file (models, URDF, C++ header, test vectors) is up to date
  2. Python IK/FK round trip; data/ik_test_vectors.csv reproduced by the Python reference
  3. MuJoCo models load; foot sites == Python FK; URDF kinematics == Python FK
  4. every keyframe is inside the joint limits and the robot stands stably on its servos
  5. ToF sensor cones (25 deg) stay clear of the robot's own legs in stance, walking swing, crouch, tall and
     high-step poses (WARN only while the sensor poses are placeholders)
"""
import math, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(ROOT, "tools"))
from hexplorer_kinematics import Hexapod, LEGS, IKError

ok_all = True
def check(name, cond, info="", warn_only=False):
    global ok_all
    if not cond and not warn_only:
        ok_all = False
    tag = "PASS" if cond else ("WARN" if warn_only else "FAIL")
    print(f"[{tag}] {name} {info}")

# 1 ----------------------------------------------------------------------------------------------
hx = Hexapod()
check("geometry.yaml loads", True, f"(geometry {hx.p['geometry_version']}, {hx.p['date']})")
import generate_all
import io, contextlib
buf = io.StringIO()
with contextlib.redirect_stdout(buf):
    fresh = generate_all.main(check=True)
check("generated files up to date with geometry.yaml", fresh, "" if fresh else "-> run: python3 tools/generate_all.py  (" + buf.getvalue().strip() + ")")

# 2 ----------------------------------------------------------------------------------------------
rng = np.random.default_rng(0); worst = 0; n = 0
for leg in LEGS:
    for _ in range(500):
        q = (rng.uniform(*hx.coxa_lim), rng.uniform(*hx.femur_lim), rng.uniform(*hx.tibia_lim))
        if not hx.pose_allowed(leg, q)[0]:
            continue
        p = hx.leg_fk(leg, q)
        try:
            q2 = hx.leg_ik(leg, p, check_limits=False)
        except IKError:
            continue
        worst = max(worst, np.linalg.norm(hx.leg_fk(leg, q2) - p)); n += 1
check("IK/FK round trip", worst < 1e-6, f"({n} poses, worst {worst*1e6:.3f} um)")
bad = 0; rows = 0
for line in open(os.path.join(ROOT, "data", "ik_test_vectors.csv")).read().splitlines()[1:]:
    leg, x, y, z, qc, qf, qt, status = line.split(","); p = np.array([float(x), float(y), float(z)]); rows += 1
    if status == "unreachable":
        try:
            hx.leg_ik(leg, p, check_limits=False); bad += 1
        except IKError:
            pass
        continue
    q = hx.leg_ik(leg, p, check_limits=False)
    bad += max(abs(a - float(b)) for a, b in zip(q, (qc, qf, qt))) > 1e-6
    bad += hx.pose_allowed(leg, q)[0] != (status == "ok")
check("ik_test_vectors.csv reproduced", bad == 0, f"({rows} rows, {bad} mismatches)")

try:
    import mujoco
except ImportError:
    print("mujoco not installed (pip install mujoco) - skipping simulator checks"); sys.exit(0 if ok_all else 1)

def random_allowed():
    qs = {}
    for leg in LEGS:
        while True:
            q = (rng.uniform(*hx.coxa_lim), rng.uniform(*hx.femur_lim), rng.uniform(*hx.tibia_lim))
            if hx.pose_allowed(leg, q)[0]:
                break
        qs[leg] = q
    return qs

# 3 + 4 --------------------------------------------------------------------------------------------
for fn in ("hexplorer.xml", "hexplorer_simple.xml"):
    path = os.path.join(ROOT, "models", fn)
    m = mujoco.MjModel.from_xml_path(path); d = mujoco.MjData(m)
    check(f"{fn} loads", m.nu == 18 and m.njnt == 19, f"(bodies {m.nbody}, actuators {m.nu}, sensors {m.nsensor}, mass {sum(m.body_mass):.3f} kg)")
    worst = 0
    for _ in range(200):
        d.qpos[:] = 0; d.qpos[3] = 1; qs = random_allowed()
        for leg in LEGS:
            for j, v in zip(("coxa", "femur", "tibia"), qs[leg]):
                d.qpos[m.jnt_qposadr[m.joint(f"{leg}_{j}").id]] = v
        mujoco.mj_kinematics(m, d)
        for leg in LEGS:
            worst = max(worst, np.linalg.norm(d.site(f"{leg}_foot_tip").xpos - hx.leg_fk(leg, qs[leg])))
    check(f"{fn} foot sites == Python FK", worst < 1e-5, f"(worst {worst*1e6:.2f} um)")
    for k in range(m.nkey):
        mujoco.mj_resetDataKeyframe(m, d, k)
        q = d.qpos[7:].reshape(6, 3)
        inside = all(hx.pose_allowed(leg, tuple(q[i]))[0] for i, leg in enumerate(LEGS))
        z0 = d.qpos[2]
        while d.time < 2.0:
            mujoco.mj_step(m, d)
        contacts = sum(d.sensor(f"{l}_contact").data[0] > 0 for l in LEGS)
        tq = max(abs(d.sensor(f"{l}_{j}_torque").data[0]) for l in LEGS for j in ("femur", "tibia"))
        stable = contacts == 6 and abs(d.qpos[2] - z0) < 0.005 and np.isfinite(d.qpos).all()
        check(f"{fn} keyframe '{m.key(k).name}'", inside and stable,
              f"(in limits {inside}, feet down {contacts}/6, height change {(d.qpos[2]-z0)*1000:+.1f} mm, max joint torque {tq:.3f} N*m)")

mu = mujoco.MjModel.from_xml_path(os.path.join(ROOT, "models", "hexplorer.urdf")); du = mujoco.MjData(mu)
worst = 0
for _ in range(200):
    qs = random_allowed()
    for leg in LEGS:
        for j, v in zip(("coxa", "femur", "tibia"), qs[leg]):
            du.qpos[mu.jnt_qposadr[mu.joint(f"{leg}_{j}").id]] = v
    mujoco.mj_kinematics(mu, du)
    for leg in LEGS:
        b = du.body(f"{leg}_tibia")
        tip = b.xpos + b.xmat.reshape(3, 3) @ np.array([0, hx.legs[leg]["foot_lateral_offset"], -hx.L2])
        worst = max(worst, np.linalg.norm(tip - hx.leg_fk(leg, qs[leg])))
check("hexplorer.urdf kinematics == Python FK", worst < 1e-5, f"(worst {worst*1e6:.2f} um, {mu.njnt} joints)")

# 5 ----------------------------------------------------------------------------------------------
m = mujoco.MjModel.from_xml_path(os.path.join(ROOT, "models", "hexplorer.xml")); d = mujoco.MjData(m)
tof = hx.p["sensors"]["tof"]; half = math.radians(tof["fov_full_deg"] / 2); rmax = tof["range_m"][1]
torso = m.body("torso").id
def cone_rays(dvec):
    dvec = np.array(dvec, float); a = np.cross(dvec, [0, 0, 1.0])
    if np.linalg.norm(a) < 1e-6:
        a = np.cross(dvec, [1.0, 0, 0])
    a /= np.linalg.norm(a); b = np.cross(dvec, a)
    rays = [dvec]
    for k in range(12):
        t = 2 * math.pi * k / 12
        for frac in (0.5, 1.0):
            r = math.tan(half * frac)
            v = dvec + r * (math.cos(t) * a + math.sin(t) * b); rays.append(v / np.linalg.norm(v))
    return rays
H = hx.p["operating_envelope"]["nominal_femur_axis_height"]["value"]
lo, hi = hx.p["operating_envelope"]["femur_axis_height_range"]["value"]
def rotate_about_hip(leg, p, ang):
    hxy = np.array(hx.legs[leg]["hip_xy"]); v = p[:2] - hxy; c, s = math.cos(ang), math.sin(ang)
    return np.array([hxy[0] + c * v[0] - s * v[1], hxy[1] + s * v[0] + c * v[1], p[2]])
scenarios = []
for height in (lo + 0.002, H, hi):
    for sw in (-0.5, 0.0, 0.5):                          # stance / walking swing about each hip
        scenarios.append((f"h={height*1000:.0f}mm swing={math.degrees(sw):+.0f}", {leg: hx.leg_ik(leg, rotate_about_hip(leg, hx.neutral_foot(leg, height), sw)) for leg in LEGS}))
for sw in (-0.6, 0.0, 0.6):                              # high step: every leg lifted (worst case for the cones)
    scenarios.append((f"high-step swing={math.degrees(sw):+.0f}", {leg: (sw, math.radians(55), math.radians(-20)) for leg in LEGS}))
hits = {u["name"]: [] for u in tof["units"]}
geomid = np.zeros(1, np.int32)
for name, qs in scenarios:
    d.qpos[:] = 0; d.qpos[3] = 1
    for leg in LEGS:
        for j, v in zip(("coxa", "femur", "tibia"), qs[leg]):
            d.qpos[m.jnt_qposadr[m.joint(f"{leg}_{j}").id]] = v
    mujoco.mj_kinematics(m, d)
    for u in tof["units"]:
        site = d.site(f"tof_{u['name']}"); R = site.xmat.reshape(3, 3)
        for v in cone_rays([0, 0, 1.0]):
            dist = mujoco.mj_ray(m, d, site.xpos, R @ v, None, 0, torso, geomid)
            if 0 <= dist <= rmax:
                hits[u["name"]].append((name, round(dist * 1000), m.body(m.geom_bodyid[geomid[0]]).name))
for u in tof["units"]:
    h = hits[u["name"]]
    check(f"ToF '{u['name']}' cone clear of the legs", not h,
          ("" if not h else f"(sees {h[0][2]} at {h[0][1]} mm in '{h[0][0]}', {len(h)} ray hits)"), warn_only=True)

print("\nALL CHECKS PASSED" if ok_all else "\nSOME CHECKS FAILED")
sys.exit(0 if ok_all else 1)
