#include "scenario.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <functional>
#include <map>
#include <stdexcept>

namespace hx {
namespace {

template <class T> void get(const YAML::Node& n, const char* key, T& out) {
    if (n && n[key]) out = n[key].as<T>();
}

using Setter = std::function<void(Scenario&, double)>;
const std::map<std::string, Setter>& setters() {
    static const std::map<std::string, Setter> m = {
        {"gait.step_length", [](Scenario& s, double v) { s.gait.step_length = v; }},
        {"gait.step_height", [](Scenario& s, double v) { s.gait.step_height = v; }},
        {"gait.speed", [](Scenario& s, double v) { s.gait.speed = v; }},
        {"gait.turn_deg_per_step", [](Scenario& s, double v) { s.gait.yaw_step = v * M_PI / 180; }},
        {"gait.body_height", [](Scenario& s, double v) { s.gait.femur_height = v; }},
        {"robot.payload_kg", [](Scenario& s, double v) { s.payload_kg = v; }},
        {"robot.mass_scale", [](Scenario& s, double v) { s.mass_scale = v; }},
        {"robot.stall_torque", [](Scenario& s, double v) { s.stall_torque = v; }},
        {"terrain.friction", [](Scenario& s, double v) { s.friction = v; }},
        {"terrain.step_height", [](Scenario& s, double v) { if (s.steps.empty()) s.steps.push_back({}); s.steps[0].height = v; }},
        {"terrain.ramp_angle_deg", [](Scenario& s, double v) { if (s.ramps.empty()) s.ramps.push_back({}); s.ramps[0].angle_deg = v; }},
    };
    return m;
}

}  // namespace

bool set_param(Scenario& s, const std::string& key, double value) {
    if (key.rfind("design.", 0) == 0) {                    // design.femur_length etc., SI units
        if (!design_known(key.substr(7))) return false;
        s.design[key.substr(7)] = value;
        return true;
    }
    auto it = setters().find(key);
    if (it == setters().end()) return false;
    it->second(s, value);
    return true;
}

std::vector<std::string> param_names() {
    std::vector<std::string> v;
    for (const auto& kv : setters()) v.push_back(kv.first);
    for (const auto& d : design_items()) v.push_back("design." + d.key);
    return v;
}

Scenario Scenario::load(const std::string& file) {
    YAML::Node y;
    try { y = YAML::LoadFile(file); } catch (const std::exception& e) { throw std::runtime_error(file + ": " + e.what()); }
    Scenario s;
    get(y, "name", s.name);
    if (YAML::Node r = y["robot"]) {
        get(r, "payload_kg", s.payload_kg);
        get(r, "mass_scale", s.mass_scale);
        get(r, "stall_torque", s.stall_torque);
    }
    if (YAML::Node d = y["design"])
        for (const auto& kv : d) {
            if (!design_known(kv.first.as<std::string>())) throw std::runtime_error(file + ": unknown design value '" + kv.first.as<std::string>() + "'");
            s.design[kv.first.as<std::string>()] = kv.second.as<double>();
        }
    if (YAML::Node g = y["gait"]) {
        get(g, "name", s.gait.name);
        get(g, "step_length", s.gait.step_length);
        get(g, "step_height", s.gait.step_height);
        get(g, "speed", s.gait.speed);
        get(g, "body_height", s.gait.femur_height);
        double turn = 0;
        get(g, "turn_deg_per_step", turn);
        s.gait.yaw_step = turn * M_PI / 180;
    }
    if (YAML::Node t = y["terrain"]) {
        get(t, "friction", s.friction);
        for (const auto& n : t["steps"]) s.steps.push_back({n["x"].as<double>(), n["height"].as<double>()});
        for (const auto& n : t["ramps"]) s.ramps.push_back({n["x"].as<double>(), n["angle_deg"].as<double>()});
        for (const auto& n : t["walls"]) s.walls.push_back({n[0].as<double>(), n[1].as<double>(), n[2].as<double>(), n[3].as<double>()});
    }
    if (YAML::Node r = y["run"]) {
        get(r, "seconds", s.seconds);
        get(r, "measure_from_x", s.measure_from_x);
    }
    if (YAML::Node p = y["pass"]) {
        get(p, "min_forward_m", s.min_forward_m);
        get(p, "max_tilt_deg", s.max_tilt_deg);
        get(p, "min_speed_ratio", s.min_speed_ratio);
        get(p, "max_wall_contacts", s.max_wall_contacts);
    }
    return s;
}

}  // namespace hx
