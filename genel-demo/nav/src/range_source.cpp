#include "range_source.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <yaml-cpp/yaml.h>

namespace nav {

namespace {
const double PI = 3.14159265358979323846;
}

SensorProfile SensorProfile::load(const std::string& sensors_yaml, const std::string& name, const std::string& geometry_yaml) {
    YAML::Node all = YAML::LoadFile(sensors_yaml);
    YAML::Node y = all[name];
    if (!y) throw std::runtime_error(sensors_yaml + ": no sensor profile '" + name + "'");
    auto need = [&](const char* key) {
        if (!y[key]) throw std::runtime_error(sensors_yaml + ": profile '" + name + "' misses '" + key + "'");
        return y[key];
    };
    SensorProfile p;
    p.name = name;
    p.noise_std = need("noise_std").as<double>();

    if (y["from_geometry"] && y["from_geometry"].as<bool>()) {
        // The fixed distance sensors: their places and directions are in geometry.yaml.
        YAML::Node tof = YAML::LoadFile(geometry_yaml)["sensors"]["tof"];
        if (!tof || !tof["units"]) throw std::runtime_error(geometry_yaml + ": missing sensors.tof.units");
        p.min_range = tof["range_m"][0].as<double>();
        p.max_range = tof["range_m"][1].as<double>();
        const double min_dir_z = y["min_dir_z"] ? y["min_dir_z"].as<double>() : -1.0;   // skip beams that look at the floor
        for (const auto& u : tof["units"]) {
            if (u["dir"][2].as<double>() < min_dir_z) continue;
            Beam b;
            b.ox = u["pos"][0].as<double>();
            b.oy = u["pos"][1].as<double>();
            b.angle = std::atan2(u["dir"][1].as<double>(), u["dir"][0].as<double>());
            p.beams.push_back(b);
        }
    } else {
        // A spinning sensor: `beams` rays spread over `fov_deg`, all from the robot centre (plus an optional mount offset).
        p.min_range = need("min_range_m").as<double>();
        p.max_range = need("max_range_m").as<double>();
        const int n = need("beams").as<int>();
        const double fov = need("fov_deg").as<double>();
        const double step = (fov >= 360.0) ? fov / n : (n > 1 ? fov / (n - 1) : 0);
        const double first = (fov >= 360.0) ? 0.0 : -fov / 2;
        const double mx = y["mount_xy_m"] ? y["mount_xy_m"][0].as<double>() : 0.0;
        const double my = y["mount_xy_m"] ? y["mount_xy_m"][1].as<double>() : 0.0;
        for (int i = 0; i < n; ++i) p.beams.push_back(Beam{mx, my, (first + i * step) * PI / 180.0});
    }
    return p;
}

SimulatedRays::SimulatedRays(const Grid& world, SensorProfile profile, unsigned seed)
    : world_(world), p_(std::move(profile)), rng_(seed) {}

double SimulatedRays::cast(double x, double y, double angle, bool& hit) const {
    // Walk the ray from square to square (Amanatides and Woo). Outside the grid counts as a wall.
    const double cs = world_.cell_size();
    const double dx = std::cos(angle), dy = std::sin(angle);
    int c = static_cast<int>(std::floor(x / cs)), r = static_cast<int>(std::floor(y / cs));
    const double inf = std::numeric_limits<double>::infinity();
    const int sc = dx > 0 ? 1 : -1, sr = dy > 0 ? 1 : -1;
    double tmx = std::abs(dx) < 1e-12 ? inf : ((dx > 0 ? c + 1 : c) * cs - x) / dx;
    double tmy = std::abs(dy) < 1e-12 ? inf : ((dy > 0 ? r + 1 : r) * cs - y) / dy;
    const double tdx = std::abs(dx) < 1e-12 ? inf : cs / std::abs(dx);
    const double tdy = std::abs(dy) < 1e-12 ? inf : cs / std::abs(dy);
    double t = 0;
    hit = false;
    if (!world_.inside(c, r) || world_.state(c, r) == State::Blocked) { hit = true; return 0; }
    while (t < p_.max_range) {
        if (tmx < tmy) { t = tmx; tmx += tdx; c += sc; }
        else { t = tmy; tmy += tdy; r += sr; }
        if (t >= p_.max_range) break;
        if (!world_.inside(c, r) || world_.state(c, r) == State::Blocked) { hit = true; return t; }
    }
    return p_.max_range;
}

std::vector<Reading> SimulatedRays::scan(const Pose& pose) {
    std::normal_distribution<double> noise(0.0, p_.noise_std > 0 ? p_.noise_std : 1.0);
    std::vector<Reading> out;
    const double cy = std::cos(pose.yaw), sy = std::sin(pose.yaw);
    for (const Beam& b : p_.beams) {
        Reading r;
        r.x = pose.x + b.ox * cy - b.oy * sy;
        r.y = pose.y + b.ox * sy + b.oy * cy;
        r.angle = pose.yaw + b.angle;
        bool hit = false;
        double d = cast(r.x, r.y, r.angle, hit);
        if (hit && p_.noise_std > 0) d += noise(rng_);
        if (hit && (d < p_.min_range || d >= p_.max_range)) hit = false, d = (d < p_.min_range) ? 0 : p_.max_range;   // out of the sensor's reach
        r.range = d;
        r.noise_std = p_.noise_std;
        r.hit = hit;
        out.push_back(r);
    }
    return out;
}

}  // namespace nav
