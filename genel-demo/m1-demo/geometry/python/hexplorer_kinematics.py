"""
Hexplorer reference kinematics (M1 geometry package, v0). Python reference for the C++ motion library (M4)
and for the generators in ../tools/.

Single source of numbers: ../geometry.yaml (SI units: metres, radians).
Conventions (full description in ../info/02_FRAMES_AND_CONVENTIONS.md):

  Body frame  : origin = centre of the top face of the top body plate; x forward, y left, z up.
  Leg frame   : origin on the hip (coxa) axis at body z = 0; x points outward along the leg's neutral
                direction (body frame rotated by the leg's yaw), z up, y = z cross x. Same definition for
                left and right legs (no mirroring of frames).
  Joints      : q_coxa  about +z_leg : + = leg swings counter-clockwise seen from above
                q_femur about -y_leg : + = knee goes UP
                q_tibia about -y_leg : + = foot swings OUTWARD (away from the body)
  Zero pose   : leg straight out, femur horizontal, tibia pointing straight down.
  Foot point  : the tip of the foot ball (lowest point at zero pose). The foot lies in a plane offset
                sideways from the hip axis by `foot_lateral_offset` (left legs -0.0135, right legs +0.0135
                in their leg frame) - the coxa IK below accounts for it.

Usage:
    from hexplorer_kinematics import Hexapod
    hx = Hexapod()                                   # loads ../geometry.yaml
    q  = hx.leg_ik("FL", foot_xyz_body)              # -> (q_coxa, q_femur, q_tibia) rad, or raises IKError
    p  = hx.leg_fk("FL", q)                          # -> foot tip xyz in the body frame
    hx.pose_allowed("FL", q)                         # -> (ok, reason)   checks the coupled joint limits
    python3 hexplorer_kinematics.py                  # runs the self-test
"""
import math, os
import yaml
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_PARAMS = os.path.join(HERE, "..", "geometry.yaml")
LEGS = ("FL", "ML", "RL", "FR", "MR", "RR")


class IKError(ValueError):
    pass


class Hexapod:
    def __init__(self, params_path=DEFAULT_PARAMS):
        with open(params_path) as f:
            self.p = yaml.safe_load(f)
        c = self.p["leg_chain"]
        self.coxa_x = c["femur_axis_offset_x"]["value"]      # hip axis -> femur axis, along the leg (m)
        self.femur_z = c["femur_axis_offset_z"]["value"]     # femur axis height relative to body z=0 (m, negative)
        self.L1 = c["femur_length"]["value"]
        self.L2 = c["tibia_length"]["value"]
        self.legs = self.p["legs"]
        lim = self.p["joint_limits"]
        self.coxa_lim = (lim["coxa"]["min"], lim["coxa"]["max"])
        self.femur_lim = (lim["femur"]["min"], lim["femur"]["max"])
        self.tibia_lim = (lim["tibia"]["min"], lim["tibia"]["max"])
        self.coupled = sorted((r["q_femur"], r["q_tibia_min"], r["q_tibia_max"]) for r in lim["coupled_femur_tibia"]["table"])

    # ---------- frames ----------
    def body_to_leg(self, leg, p_body):
        L = self.legs[leg]; c, s = math.cos(L["yaw"]), math.sin(L["yaw"])
        dx, dy = p_body[0] - L["hip_xy"][0], p_body[1] - L["hip_xy"][1]
        return np.array([c * dx + s * dy, -s * dx + c * dy, p_body[2]])

    def leg_to_body(self, leg, p_leg):
        L = self.legs[leg]; c, s = math.cos(L["yaw"]), math.sin(L["yaw"])
        return np.array([L["hip_xy"][0] + c * p_leg[0] - s * p_leg[1],
                         L["hip_xy"][1] + s * p_leg[0] + c * p_leg[1], p_leg[2]])

    # ---------- forward kinematics ----------
    def leg_fk_legframe(self, leg, q):
        qc, qf, qt = q
        yoff = self.legs[leg]["foot_lateral_offset"]
        d = self.coxa_x + self.L1 * math.cos(qf) + self.L2 * math.sin(qf + qt)     # along the (swung) leg
        z = self.femur_z + self.L1 * math.sin(qf) - self.L2 * math.cos(qf + qt)
        c, s = math.cos(qc), math.sin(qc)
        return np.array([c * d - s * yoff, s * d + c * yoff, z])

    def leg_fk(self, leg, q):
        return self.leg_to_body(leg, self.leg_fk_legframe(leg, q))

    def knee_fk(self, leg, q):
        qc, qf, _ = q
        d = self.coxa_x + self.L1 * math.cos(qf); z = self.femur_z + self.L1 * math.sin(qf)
        c, s = math.cos(qc), math.sin(qc)
        return self.leg_to_body(leg, np.array([c * d, s * d, z]))

    # ---------- inverse kinematics ----------
    def leg_ik(self, leg, p_body, check_limits=True):
        """Foot tip target in the BODY frame -> (q_coxa, q_femur, q_tibia). Knee-up solution."""
        px, py, pz = self.body_to_leg(leg, p_body)
        yoff = self.legs[leg]["foot_lateral_offset"]
        r2 = px * px + py * py
        if r2 <= yoff * yoff:
            raise IKError("target too close to the hip axis")
        u = math.sqrt(r2 - yoff * yoff)                       # in-plane distance from the hip axis
        qc = math.atan2(py, px) - math.atan2(yoff, u)
        d, h = u - self.coxa_x, pz - self.femur_z            # target relative to the femur axis
        r = math.hypot(d, h)
        if r > self.L1 + self.L2 - 1e-9 or r < abs(self.L1 - self.L2) + 1e-9:
            raise IKError(f"target out of reach (distance from femur axis {r*1000:.1f} mm)")
        # 2-link: knee angle t2 (relative), foot = L1*e(t1) + L2*e(t1+t2); tibia zero points down -> q_tibia = t2 + pi/2
        cos_t2 = (r * r - self.L1 ** 2 - self.L2 ** 2) / (2 * self.L1 * self.L2)
        best = None
        for t2 in (-math.acos(max(-1.0, min(1.0, cos_t2))), math.acos(max(-1.0, min(1.0, cos_t2)))):
            t1 = math.atan2(h, d) - math.atan2(self.L2 * math.sin(t2), self.L1 + self.L2 * math.cos(t2))
            knee_z = self.L1 * math.sin(t1)
            cand = (knee_z, (qc, t1, t2 + math.pi / 2))
            if best is None or cand[0] > best[0]:
                best = cand                                  # knee-up branch
        q = tuple(_wrap(a) for a in best[1])
        if check_limits:
            ok, why = self.pose_allowed(leg, q)
            if not ok:
                raise IKError(why)
        return q

    # ---------- limits ----------
    def tibia_range_for(self, q_femur):
        """Allowed tibia interval at a femur angle (conservative: intersection of the two bracketing rows)."""
        rows = self.coupled
        if q_femur < rows[0][0] or q_femur > rows[-1][0]:
            return None
        for a, b in zip(rows, rows[1:]):
            if a[0] <= q_femur <= b[0]:
                return (max(a[1], b[1]), min(a[2], b[2]))
        return (rows[-1][1], rows[-1][2])

    def pose_allowed(self, leg, q, margin=0.0):
        qc, qf, qt = q
        if not (self.coxa_lim[0] + margin <= qc <= self.coxa_lim[1] - margin):
            return False, f"coxa {math.degrees(qc):.1f} deg outside limits"
        if not (self.femur_lim[0] + margin <= qf <= self.femur_lim[1] - margin):
            return False, f"femur {math.degrees(qf):.1f} deg outside limits"
        rng = self.tibia_range_for(qf)
        if rng is None or not (rng[0] + margin <= qt <= rng[1] - margin):
            return False, f"tibia {math.degrees(qt):.1f} deg outside the coupled range at femur {math.degrees(qf):.1f} deg"
        return True, "ok"

    # ---------- convenience ----------
    def neutral_foot(self, leg, body_height=None, reach=None):
        """Neutral stance foot position (body frame). body_height = femur-axis height above ground;
        reach = horizontal distance foot <-> femur axis. Defaults from operating_envelope."""
        env = self.p["operating_envelope"]
        H = env["nominal_femur_axis_height"]["value"] if body_height is None else body_height
        d = env["nominal_stance_reach"]["value"] if reach is None else reach
        yoff = self.legs[leg]["foot_lateral_offset"]
        return self.leg_to_body(leg, np.array([self.coxa_x + d, yoff, self.femur_z - H]))

    def torso_height_for(self, body_height):
        """Height of the body origin (top-plate top) above the ground when the femur axis is at body_height."""
        return body_height - self.femur_z


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _self_test():
    hx = Hexapod()
    rng = np.random.default_rng(0)
    worst = 0.0; n = 0
    for leg in LEGS:
        for _ in range(2000):
            q = (rng.uniform(*hx.coxa_lim), rng.uniform(*hx.femur_lim), rng.uniform(*hx.tibia_lim))
            if not hx.pose_allowed(leg, q)[0]:
                continue
            p = hx.leg_fk(leg, q)
            try:
                q2 = hx.leg_ik(leg, p, check_limits=False)
            except IKError:
                continue
            worst = max(worst, np.linalg.norm(hx.leg_fk(leg, q2) - p)); n += 1
    print(f"FK(IK(p)) round trip over {n} random allowed poses: worst error {worst*1e6:.3f} um")
    for leg in LEGS:
        p = hx.neutral_foot(leg); q = hx.leg_ik(leg, p)
        print(f"  {leg} neutral foot {np.round(p*1000,1)} mm -> q = {np.round(np.degrees(q),1)} deg")
    assert worst < 1e-6
    print("self-test OK")


if __name__ == "__main__":
    _self_test()
