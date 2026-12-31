#include "design.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <stdexcept>

#include "robot_spec.hpp"

namespace hx {
namespace {

constexpr double kDeg = M_PI / 180;
using Path = std::vector<std::string>;

struct Where {
    std::vector<std::pair<Path, double>> targets;   // every yaml number that moves with this item, with a sign
    Path status;                                    // where its status ("cad", "estimate"...) is written
    double total_mass_per_unit = 0;                 // mass_total grows by this much per unit of change
};

const std::map<std::string, Where>& where() {
    static const std::map<std::string, Where> w = {
        {"servo_stall_torque", {{{{"servo", "stall_torque", "value"}, 1}}, {"servo", "stall_torque", "status"}}},
        {"servo_no_load_speed", {{{{"servo", "no_load_speed", "value"}, 1}}, {"servo", "no_load_speed", "status"}}},
        {"servo_kp", {{{{"servo_model_sim", "kp"}, 1}}, {"servo_model_sim", "status"}}},
        {"servo_armature", {{{{"servo_model_sim", "armature"}, 1}}, {"servo_model_sim", "status"}}},
        {"femur_length", {{{{"leg_chain", "femur_length", "value"}, 1}}, {"leg_chain", "femur_length", "status"}}},
        {"tibia_length", {{{{"leg_chain", "tibia_length", "value"}, 1}}, {"leg_chain", "tibia_length", "status"}}},
        {"femur_axis_offset_x", {{{{"leg_chain", "femur_axis_offset_x", "value"}, 1}}, {"leg_chain", "femur_axis_offset_x", "status"}}},
        {"foot_radius", {{{{"leg_chain", "foot_radius", "value"}, 1}}, {"leg_chain", "foot_radius", "status"}}},
        {"coxa_limit", {{{{"joint_limits", "coxa", "max"}, 1}, {{"joint_limits", "coxa", "min"}, -1}}, {"joint_limits", "coxa", "status"}}},
        {"femur_min", {{{{"joint_limits", "femur", "min"}, 1}}, {"joint_limits", "femur", "status"}}},
        {"femur_max", {{{{"joint_limits", "femur", "max"}, 1}}, {"joint_limits", "femur", "status"}}},
        {"tibia_min", {{{{"joint_limits", "tibia", "min"}, 1}}, {"joint_limits", "tibia", "status"}}},
        {"tibia_max", {{{{"joint_limits", "tibia", "max"}, 1}}, {"joint_limits", "tibia", "status"}}},
        {"coxa_mass", {{{{"links", "coxa_L", "mass"}, 1}, {{"links", "coxa_R", "mass"}, 1}}, {"mass_status"}, 6}},
        {"femur_mass", {{{{"links", "femur_L", "mass"}, 1}, {{"links", "femur_R", "mass"}, 1}}, {"mass_status"}, 6}},
        {"tibia_mass", {{{{"links", "tibia_L", "mass"}, 1}, {{"links", "tibia_R", "mass"}, 1}}, {"mass_status"}, 6}},
    };
    return w;
}

YAML::Node at(const YAML::Node& root, const Path& p) {
    YAML::Node cur = YAML::Clone(root);
    for (const auto& k : p) {
        if (!cur.IsMap() || !cur[k]) throw std::runtime_error("geometry.yaml: missing key " + k);
        cur = cur[k];
    }
    return cur;
}

YAML::Node battery(YAML::Node& g) {
    for (auto n : g["electronics"])
        if (n["name"].as<std::string>() == "battery_2S") return n;
    throw std::runtime_error("geometry.yaml: electronics has no battery_2S");
}

}  // namespace

const std::vector<DesignItem>& design_items() {
    static const std::vector<DesignItem> d = {
        {"servo_stall_torque", "Servo stall torque", "N*m", "Servo", 1, 0.05, 0.6, 0.01},
        {"servo_no_load_speed", "Servo no-load speed", "rad/s", "Servo", 1, 3, 25, 0.25},
        {"servo_kp", "Servo stiffness (kp)", "N*m/rad", "Servo", 1, 0.5, 6, 0.1},
        {"servo_armature", "Servo rotor inertia", "kg*m2", "Servo", 1, 0, 0.001, 0.00005},
        {"femur_length", "Femur length", "mm", "Leg", 0.001, 20, 70, 1},
        {"tibia_length", "Tibia length (to foot tip)", "mm", "Leg", 0.001, 30, 100, 1},
        {"femur_axis_offset_x", "Hip to femur axis", "mm", "Leg", 0.001, 5, 40, 1},
        {"foot_radius", "Foot ball radius", "mm", "Leg", 0.001, 2, 10, 0.5},
        {"coxa_limit", "Coxa swing, plus and minus", "deg", "Joint limits", kDeg, 10, 60, 1},
        {"femur_min", "Femur lowest", "deg", "Joint limits", kDeg, -80, 0, 1},
        {"femur_max", "Femur highest", "deg", "Joint limits", kDeg, 20, 90, 1},
        {"tibia_min", "Tibia lowest", "deg", "Joint limits", kDeg, -90, 0, 1},
        {"tibia_max", "Tibia highest", "deg", "Joint limits", kDeg, 10, 90, 1},
        {"battery_mass", "Battery mass", "g", "Mass", 0.001, 50, 400, 5},
        {"coxa_mass", "Coxa link, each of 6", "g", "Mass", 0.001, 5, 60, 1},
        {"femur_mass", "Femur link, each of 6", "g", "Mass", 0.001, 2, 40, 1},
        {"tibia_mass", "Tibia link, each of 6", "g", "Mass", 0.001, 5, 60, 1},
    };
    return d;
}

bool design_known(const std::string& key) {
    for (const auto& d : design_items()) if (d.key == key) return true;
    return false;
}

std::vector<DesignValue> design_defaults(const std::string& file) {
    YAML::Node g = YAML::LoadFile(file);
    std::vector<DesignValue> out;
    for (const auto& d : design_items()) {
        DesignValue v{d.key, 0, "", ""};
        if (d.key == "battery_mass") {
            YAML::Node b = battery(g);
            v.si = b["mass"].as<double>();
            v.status = b["status"].as<std::string>("");
        } else {
            const Where& w = where().at(d.key);
            v.si = at(g, w.targets[0].first).as<double>() * w.targets[0].second;
            const Path& sp = w.status;
            YAML::Node s = sp.size() == 1 ? g[sp[0]] : at(g, sp);
            v.status = s.IsScalar() ? s.as<std::string>() : "";
        }
        out.push_back(v);
    }
    return out;
}

// Used by RobotSpec::load: change the numbers in the loaded yaml before anything reads them.
void apply_design(YAML::Node& g, const Design& design) {
    for (const auto& kv : design) {
        if (!design_known(kv.first)) throw std::runtime_error("unknown design value '" + kv.first + "'");
        if (kv.first == "battery_mass") {
            YAML::Node b = battery(g);
            const double delta = kv.second - b["mass"].as<double>();
            b["mass"] = kv.second;
            g["links"]["torso"]["mass"] = g["links"]["torso"]["mass"].as<double>() + delta;   // the battery rides on the body
            g["mass_total"] = g["mass_total"].as<double>() + delta;
            continue;
        }
        const Where& w = where().at(kv.first);
        const double before = at(g, w.targets[0].first).as<double>() * w.targets[0].second;
        for (const auto& t : w.targets) {
            YAML::Node n = g;
            for (size_t i = 0; i + 1 < t.first.size(); ++i) n.reset(n[t.first[i]]);   // reset, not =, which would overwrite the node
            n[t.first.back()] = kv.second * t.second;
        }
        if (w.total_mass_per_unit != 0) g["mass_total"] = g["mass_total"].as<double>() + (kv.second - before) * w.total_mass_per_unit;
    }
}

}  // namespace hx
