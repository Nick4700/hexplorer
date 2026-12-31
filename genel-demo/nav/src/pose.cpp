#include "pose.hpp"

#include <cmath>
#include <stdexcept>
#include <yaml-cpp/yaml.h>

namespace nav {

OdometryNoise OdometryNoise::load(const std::string& sensors_yaml) {
    YAML::Node y = YAML::LoadFile(sensors_yaml)["odometry"];
    if (!y || !y["distance_error_frac"] || !y["yaw_error_deg_per_m"])
        throw std::runtime_error(sensors_yaml + ": missing odometry.distance_error_frac or odometry.yaw_error_deg_per_m");
    return OdometryNoise{y["distance_error_frac"].as<double>(), y["yaw_error_deg_per_m"].as<double>()};
}

DeadReckoning::DeadReckoning(Pose start, OdometryNoise noise, unsigned seed) : p_(start), n_(noise), rng_(seed) {}

void DeadReckoning::move(double distance, double yaw_change) {
    std::normal_distribution<double> unit(0.0, 1.0);
    const double d = distance * (1.0 + n_.distance_error_frac * unit(rng_));
    const double drift = std::abs(distance) * n_.yaw_error_deg_per_m * 3.14159265358979323846 / 180.0 * unit(rng_);
    p_.x += d * std::cos(p_.yaw);
    p_.y += d * std::sin(p_.yaw);
    p_.yaw += yaw_change + drift;
}

void DeadReckoning::marker_fix(const Pose& known) { p_ = known; }

}  // namespace nav
