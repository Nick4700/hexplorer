#pragma once

#include <algorithm>
#include <cmath>

namespace hexplorer {
struct Vector3 {
    float x, y, z;
};

struct Attitude {
    float roll_rad, pitch_rad;
    bool upside_down;
};

/// Supply fresh, body-frame M2 samples (m/s², rad/s, s).
/// This estimator does not access I²C or schedule work.
class Orientation {
public:
    bool update(Vector3 accel, Vector3 gyro, float dt, Attitude& out) {
        const float magnitude = norm(accel);
        if (!std::isfinite(magnitude) || !std::isfinite(norm(gyro)) ||
            !std::isfinite(dt) || dt <= 0.f || dt > 0.25f) {
            return false;
        }
        const bool gravity_sample = magnitude >= 7.8f && magnitude <= 11.8f;
        if (!initialized_) {
            if (!gravity_sample) return false;
            up_ = scaled(accel, 1.f / magnitude);
            initialized_ = true;
        } else {
            // Rotate the world-up vector into the updated body frame.
            const float speed = norm(gyro);
            if (speed > 0.f) {
                const Vector3 axis = scaled(gyro, 1.f / speed);
                const Vector3 cross{axis.y * up_.z - axis.z * up_.y,
                                    axis.z * up_.x - axis.x * up_.z,
                                    axis.x * up_.y - axis.y * up_.x};
                const float dot = axis.x * up_.x + axis.y * up_.y + axis.z * up_.z;
                const float c = std::cos(speed * dt);
                const float s = std::sin(speed * dt);
                up_ = {c * up_.x - s * cross.x + (1.f - c) * dot * axis.x,
                       c * up_.y - s * cross.y + (1.f - c) * dot * axis.y,
                       c * up_.z - s * cross.z + (1.f - c) * dot * axis.z};
            }
            if (gravity_sample) {
                const float gain = dt / (0.35f + dt);
                const Vector3 measured = scaled(accel, 1.f / magnitude);
                up_ = {(1.f - gain) * up_.x + gain * measured.x,
                       (1.f - gain) * up_.y + gain * measured.y,
                       (1.f - gain) * up_.z + gain * measured.z};
            }
            up_ = scaled(up_, 1.f / norm(up_));
        }

        // The two thresholds provide hysteresis around the upside-down state.
        upside_down_ = up_.z < (upside_down_ ? -0.174f : -0.5f);
        out = {std::atan2(up_.y, up_.z),
               std::atan2(-up_.x, std::hypot(up_.y, up_.z)), upside_down_};
        return true;
    }

private:
    static float norm(Vector3 v) {
        return std::hypot(v.x, v.y, v.z);
    }

    static Vector3 scaled(Vector3 v, float scale) {
        return {scale * v.x, scale * v.y, scale * v.z};
    }

    Vector3 up_{0.f, 0.f, 1.f};
    bool initialized_ = false;
    bool upside_down_ = false;
};
}