"""Audit of geometry.yaml against the project promises. Read only: it never changes the yaml.

Run:  python3 tools/audit_geometry.py      (needs build/libhexplorer_motion.so, see README)
"""
import sys, math
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "python"))
import hexlib, gait
from gait_path import foot_target
g = hexlib.GEOMETRY
env = g["operating_envelope"]; chain = g["leg_chain"]; body = g["body"]
oz = chain["femur_axis_offset_z"]["value"]; ox = chain["femur_axis_offset_x"]["value"]
Lf = chain["femur_length"]["value"]; Lt = chain["tibia_length"]["value"]
nom = env["nominal_femur_axis_height"]["value"]; lo, hi = env["femur_axis_height_range"]["value"]
plate_half_x = body["top_plate"]["extent_x"][1]; plate_half_y = body["top_plate"]["extent_y"][1]
L = body["length_x"]; stall = g["servo"]["stall_torque"]["value"]; mass = g["mass_total"]
print("== 1. Heights against the project promises (H = floor to top of body shell, default stand)")
H = nom - oz
print("H (plate top at nominal stand)         = %.1f mm" % (H*1000))
print("0.3 H  (step to climb)                  = %.1f mm" % (0.3*H*1000))
print("0.6 H  (crouch limit)                   = %.1f mm" % (0.6*H*1000))
print("0.8 H  (gap to pass)                    = %.1f mm" % (0.8*H*1000))
print("lowest walking pose in yaml (femur %.0f mm): plate top = %.1f mm = %.0f%% of H" % (lo*1000, (lo-oz)*1000, 100*(lo-oz)/H))
print("femur axis height needed for 0.6 H      = %.1f mm (yaml minimum is %.0f mm)" % ((0.6*H+oz)*1000, lo*1000))
hs = g["body"]["hip_servo_top_z"]
print("hip servos stick up %.1f mm above the plate -> top of servos at crouch = %.1f mm" % (hs*1000, (lo-oz+hs)*1000))
tof_up = max(u["pos"][2] for u in g["sensors"]["tof"]["units"])
print("highest ToF sensor %.0f mm above plate -> %.0f mm above ground at crouch (gap 0.8H = %.1f mm)" % (tof_up*1000, (lo-oz+tof_up)*1000, 0.8*H*1000))
print("belly clearance at stand = %.1f mm, at crouch = %.1f mm" % ((nom-oz-0.0393)*1000, (lo-oz-0.0393)*1000))

print("\n== 1b. The final robot has a cover on top: H grows. The cover moves with the body, so it adds the same height to H and to the crouched height")
print("%-34s %7s %7s %7s %7s | %-22s | %-22s" % ("cover top above plate", "H", "0.3H", "0.6H", "0.8H", "lowest pose top (ratio)", "climb 0.3H (26 mm tested ok)"))
for name, c in (("none (naked, today)", 0.0), ("hides hip servos (%.1f mm)" % (hs*1000), hs), ("25 mm", 0.025), ("ToF sensor height (%.0f mm)" % (tof_up*1000), tof_up)):
    Hc = H + c; low = lo - oz + c
    print("%-34s %6.1f %7.1f %7.1f %7.1f | %6.1f mm  (%3.0f%% of H) | %s" % (name, Hc*1000, 0.3*Hc*1000, 0.6*Hc*1000, 0.8*Hc*1000, low*1000, 100*low/Hc,
          "ok" if 0.3*Hc <= 0.026 else "needs %.1f mm" % (0.3*Hc*1000)))
print("crouch promise: lowest top <= 0.6 H.  gap promise: lowest top <= 0.8 H.  A cover raises both sides, so the ratio gets WORSE, not better.")

print("\n== 2. Leg size against body")
print("femur %.1f + tibia %.1f = %.1f mm of leg; body %.0f x %.0f mm. Old draft interfaces/geometry.yaml: femur 80, tibia 120, coxa 45 mm." % (Lf*1000, Lt*1000, (Lf+Lt)*1000, L*1000, body["width_y"]*1000))
feet = {}
for n in hexlib.LEG_ORDER:
    x, y, z = hexlib.nominal_foot(n)
    leg = g["legs"][n]; hx, hy = leg["hip_xy"]; c, s = math.cos(leg["yaw"]), math.sin(leg["yaw"])
    feet[n] = (hx + c*x - s*y, hy + s*x + c*y)
for n in hexlib.LEG_ORDER:
    fx, fy = feet[n]
    print("  foot %s at x=%+.1f y=%+.1f mm; beyond plate edge: x by %+.1f mm, y by %+.1f mm" % (n, fx*1000, fy*1000, (abs(fx)-plate_half_x)*1000, (abs(fy)-plate_half_y)*1000))
mx = sum(f[0] for f in feet.values())/6; my = sum(f[1] for f in feet.values())/6
print("  centre of the six feet = (%+.1f, %+.1f) mm; torso CoM x = %+.1f mm" % (mx*1000, my*1000, g["links"]["torso"]["com"][0]*1000))
print("  all feet are shifted FORWARD of their hip axes by the lateral offset (same direction on every leg)")

print("\n== 3. Tripod support triangle: distance from the CoM to the nearest edge")
com = (g["links"]["torso"]["com"][0], 0.0)
for grp in ("A", "B"):
    pts = [feet[n] for n in g["tripod_groups"][grp]]
    best = 9
    for i in range(3):
        (x1, y1), (x2, y2) = pts[i], pts[(i+1) % 3]
        d = abs((x2-x1)*(y1-com[1]) - (x1-com[0])*(y2-y1)) / math.hypot(x2-x1, y2-y1)
        best = min(best, d)
    print("  group %s: CoM is %.1f mm from the nearest triangle edge" % (grp, best*1000))

print("\n== 4. How high can a foot lift from the standing pose, and how long a step (path along the walking direction)?")
def clean(leg, height, L_, H_, margin):
    for i in range(200):
        x, y, z, _ = foot_target(leg, i/200, L_, H_, 0.5, height)
        q = hexlib.ik(hexlib.leg_index(leg), x, y, z)
        if q is None or hexlib.check_limits(q, margin) != 0: return False
    return True
for margin_deg in (5, 0):
    m = math.radians(margin_deg)
    print("  with %d deg margin:" % margin_deg)
    for h in (0.030, 0.035, 0.040, 0.045, 0.050, 0.055):
        ok = [x/1000 for x in range(1, 41) if all(clean(n, h, 0.04, x/1000, m) for n in hexlib.LEG_ORDER)]
        okL = [x/1000 for x in range(0, 101, 2) if all(clean(n, h, x/1000, 0.010, m) for n in hexlib.LEG_ORDER)]
        print("    femur axis %2.0f mm: max step height (step length 40) = %s mm; max step length (height 10) = %s mm" % (
            h*1000, ("%.0f" % (max(ok)*1000)) if ok else "none", ("%.0f" % (max(okL)*1000)) if okL else "none"))

print("\n== 5. Servo torque against what the project needs")
w = mass*9.81
print("weight %.2f N (%.2f kgf). MG90S stall %.3f N*m (datasheet 6 V); old docs assumed MG996R 0.98 N*m (%.1fx more)" % (w, mass, stall, 0.98/stall))
reach_zero = Lf
print("zero-pose foot is %.0f mm from the femur axis: one femur servo holds %.1f N, three legs together %.1f N vs weight %.1f N (%.0f%% of capacity, before real-world derating)" % (
    reach_zero*1000, stall/reach_zero, 3*stall/reach_zero, w, 100*w/(3*stall/reach_zero)))
