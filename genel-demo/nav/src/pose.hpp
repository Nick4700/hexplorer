// Position guess: where is the robot? Counts its own steps and turns (drifts), and snaps back when a floor marker is seen.
#pragma once
#include <random>
#include <string>

#include "range_source.hpp"

namespace nav {

struct OdometryNoise {
    double distance_error_frac = 0;   // each step length is off by this share (standard deviation)
    double yaw_error_deg_per_m = 0;   // turn sensor drift per metre walked (standard deviation)
    static OdometryNoise load(const std::string& sensors_yaml);   // key `odometry:`
};

class DeadReckoning {
public:
    DeadReckoning(Pose start, OdometryNoise noise, unsigned seed = 1);
    void move(double distance, double yaw_change_rad);   // walk `distance` metres along the heading, then turn
    void marker_fix(const Pose& known);                  // a floor marker with a known place was seen
    const Pose& pose() const { return p_; }

private:
    Pose p_;
    OdometryNoise n_;
    std::mt19937 rng_;
};

}  // namespace nav
