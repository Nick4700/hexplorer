"""One foot's path over one gait cycle (phase 0..1).

Stance (foot on the ground, body moves forward over it): the foot slides backward in a straight
line relative to the body. Swing (foot in the air): the foot comes forward on a half ellipse; its
forward motion eases in and out (zero speed at lift-off and touchdown) so servos are not jerked.

Walking backward: use a negative step_length. Turning: yaw_step = body rotation per step in radians
(+ = counter-clockwise, to the left); every foot also moves on an arc around the body centre.
"""
import math

import hexlib


def foot_target(leg_name, phase, step_length, step_height, duty=0.5, femur_height=None, yaw_step=0.0):
    """Foot position in the leg frame at gait phase [0,1). duty = fraction of the cycle on the ground.

    Returns (x, y, z, is_swing).
    """
    x0, y0, z0 = hexlib.nominal_foot(leg_name, femur_height)
    dx, dy = hexlib.forward_dir_in_leg_frame(leg_name)  # forward, in the leg frame
    phase = phase % 1.0
    if phase < duty:  # stance: front -> back
        t = phase / duty
        u = 0.5 - t               # +0.5 ... -0.5 (share of the step)
        lift = 0.0
        swing = False
    else:  # swing: back -> front, eased
        t = (phase - duty) / (1.0 - duty)
        u = -0.5 * math.cos(math.pi * t)   # -0.5 ... +0.5, zero speed at both ends
        lift = step_height * math.sin(math.pi * t) ** 1.5   # also leaves/lands the ground smoothly
        swing = True
    x, y = x0 + dx * step_length * u, y0 + dy * step_length * u
    if yaw_step:
        # rotate the foot about the body centre by yaw_step * u (same shape as the step: front -> back)
        idx = hexlib.leg_index(leg_name)
        bx, by, _ = hexlib.leg_to_body(idx, x, y)
        a = yaw_step * u
        c, s = math.cos(a), math.sin(a)
        x, y, _ = hexlib.body_to_leg(idx, c * bx - s * by, s * bx + c * by)
    return x, y, z0 + lift, swing
