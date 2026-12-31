// Six-leg gaits (tripod, wave): where each foot should be at a given gait phase.
// Body frame: x forward, y left. Port of m4-demo/gait/python/gait.py + gait_path.py.
#pragma once
#include <string>
#include <vector>

#include "robot_spec.hpp"

namespace hx {

struct GaitSettings {
    std::string name = "tripod";   // "tripod" or "wave"
    double step_length = 0.04;     // m (negative = walk backward)
    double step_height = 0.015;    // m
    double speed = 0.5;            // gait cycles per second
    double yaw_step = 0.0;         // body rotation per step, rad (+ = left)
    double femur_height = 0.0;     // femur axis height above ground, m (0 = nominal from the yaml)
};

struct LegTarget {
    int leg = 0;
    Vec3 foot;                     // in the leg frame
    bool swing = false;
    int limit = 0;                 // 0 ok, 1..3 which joint is out of its limit, -1 unreachable
    Joints q;                      // valid only when limit != -1
};

// Per-leg phase offset (cycles) and the fraction of the cycle spent on the ground.
struct Timing { std::vector<double> offset; double duty; };
Timing gait_timing(const RobotSpec& spec, const std::string& gait);   // throws on an unknown gait name

double body_speed(const RobotSpec& spec, const GaitSettings& g);       // m/s the gait maths predicts
std::vector<LegTarget> leg_targets(const RobotSpec& spec, const GaitSettings& g, double phase,
                                   double step_scale = 1.0);           // step_scale eases length/height/turn in

}  // namespace hx
