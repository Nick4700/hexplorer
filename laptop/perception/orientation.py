"""Python port of firmware/src/estimation/orientation.h for standalone laptop evaluation."""
from math import atan2, cos, hypot, isfinite, sin


def _norm3(v):
    return hypot(hypot(v[0], v[1]), v[2])


def _scaled3(v, scale):
    return (scale * v[0], scale * v[1], scale * v[2])


def _clean_zero(value):
    return 0.0 if value == 0.0 else float(value)


class OrientationEstimator:
    """Complementary attitude and upside-down estimator matching firmware Orientation."""

    def __init__(self):
        self.reset()

    def reset(self):
        self._up = (0.0, 0.0, 1.0)
        self._initialized = False
        self._upside_down = False

    def update(self, accel, gyro, dt):
        """Process one body-frame sample (m/s^2, rad/s, s). Returns attitude dict or None."""
        ax, ay, az = float(accel[0]), float(accel[1]), float(accel[2])
        gx, gy, gz = float(gyro[0]), float(gyro[1]), float(gyro[2])
        dt = float(dt)

        magnitude = _norm3((ax, ay, az))
        gyro_speed = _norm3((gx, gy, gz))
        if (
            not isfinite(magnitude)
            or not isfinite(gyro_speed)
            or not isfinite(dt)
            or dt <= 0.0
            or dt > 0.25
        ):
            return None

        gravity_sample = 7.8 <= magnitude <= 11.8
        if not self._initialized:
            if not gravity_sample:
                return None
            self._up = _scaled3((ax, ay, az), 1.0 / magnitude)
            self._initialized = True
        else:
            if gyro_speed > 0.0:
                ux, uy, uz = self._up
                kx, ky, kz = _scaled3((gx, gy, gz), 1.0 / gyro_speed)
                cx = ky * uz - kz * uy
                cy = kz * ux - kx * uz
                cz = kx * uy - ky * ux
                dot = kx * ux + ky * uy + kz * uz
                c = cos(gyro_speed * dt)
                s = sin(gyro_speed * dt)
                self._up = (
                    c * ux - s * cx + (1.0 - c) * dot * kx,
                    c * uy - s * cy + (1.0 - c) * dot * ky,
                    c * uz - s * cz + (1.0 - c) * dot * kz,
                )
            if gravity_sample:
                gain = dt / (0.35 + dt)
                mx, my, mz = _scaled3((ax, ay, az), 1.0 / magnitude)
                ux, uy, uz = self._up
                self._up = (
                    (1.0 - gain) * ux + gain * mx,
                    (1.0 - gain) * uy + gain * my,
                    (1.0 - gain) * uz + gain * mz,
                )
            up_norm = _norm3(self._up)
            self._up = _scaled3(self._up, 1.0 / up_norm)

        ux, uy, uz = self._up
        self._upside_down = uz < (-0.174 if self._upside_down else -0.5)
        return {
            "roll_rad": _clean_zero(atan2(uy, uz)),
            "pitch_rad": _clean_zero(atan2(-ux, hypot(uy, uz))),
            "upside_down": bool(self._upside_down),
        }
