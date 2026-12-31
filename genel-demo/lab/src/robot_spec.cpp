#include "robot_spec.hpp"

#include <yaml-cpp/yaml.h>

#include "design.hpp"

#include <cmath>
#include <stdexcept>

namespace hx {
namespace {

// Walk down the yaml by keys; stop with the full path if one is missing.
YAML::Node need(const YAML::Node& root, std::initializer_list<const char*> path) {
    YAML::Node cur = YAML::Clone(root);
    std::string where;
    for (const char* key : path) {
        where += std::string(where.empty() ? "" : "/") + key;
        if (!cur.IsMap() || !cur[key]) throw std::runtime_error("geometry.yaml: missing key " + where);
        cur = cur[key];
    }
    return cur;
}
double num(const YAML::Node& root, std::initializer_list<const char*> path) { return need(root, path).as<double>(); }

}  // namespace

RobotSpec RobotSpec::load(const std::string& file, const std::map<std::string, double>& design) {
    YAML::Node g = YAML::LoadFile(file);
    apply_design(g, design);
    RobotSpec s;
    s.version = need(g, {"geometry_version"}).as<std::string>();
    if (need(g, {"units", "angle"}).as<std::string>() != "rad" || need(g, {"units", "length"}).as<std::string>() != "m")
        throw std::runtime_error("geometry.yaml: expected metres and radians");

    YAML::Node groups = need(g, {"tripod_groups"});
    for (const auto& name : need(g, {"leg_order"})) {
        Leg leg;
        leg.name = name.as<std::string>();
        YAML::Node y = need(g, {"legs", leg.name.c_str()});
        leg.hip_x = y["hip_xy"][0].as<double>();
        leg.hip_y = y["hip_xy"][1].as<double>();
        leg.yaw = y["yaw"].as<double>();
        leg.lateral = y["foot_lateral_offset"].as<double>();
        for (const auto& m : groups["A"]) leg.tripod_a |= (m.as<std::string>() == leg.name);
        s.legs.push_back(leg);
    }
    if (s.legs.size() != 6) throw std::runtime_error("geometry.yaml: leg_order must have 6 legs");

    s.femur_axis_x = num(g, {"leg_chain", "femur_axis_offset_x", "value"});
    s.femur_axis_z = num(g, {"leg_chain", "femur_axis_offset_z", "value"});
    s.femur_len = num(g, {"leg_chain", "femur_length", "value"});
    s.tibia_len = num(g, {"leg_chain", "tibia_length", "value"});
    s.coxa_min = num(g, {"joint_limits", "coxa", "min"});
    s.coxa_max = num(g, {"joint_limits", "coxa", "max"});
    s.femur_min = num(g, {"joint_limits", "femur", "min"});
    s.femur_max = num(g, {"joint_limits", "femur", "max"});
    s.tibia_min = num(g, {"joint_limits", "tibia", "min"});
    s.tibia_max = num(g, {"joint_limits", "tibia", "max"});
    for (const auto& row : need(g, {"joint_limits", "coupled_femur_tibia", "table"})) {
        s.table_femur.push_back(row["q_femur"].as<double>());
        s.table_tibia_min.push_back(row["q_tibia_min"].as<double>());
        s.table_tibia_max.push_back(row["q_tibia_max"].as<double>());
    }
    s.nominal_height = num(g, {"operating_envelope", "nominal_femur_axis_height", "value"});
    s.nominal_reach = num(g, {"operating_envelope", "nominal_stance_reach", "value"});
    s.stall_torque = num(g, {"servo", "stall_torque", "value"});
    s.body_length = num(g, {"body", "length_x"});
    s.mass_total = num(g, {"mass_total"});
    s.no_load_speed = num(g, {"servo", "no_load_speed", "value"});
    s.servo_kp = num(g, {"servo_model_sim", "kp"});
    s.servo_armature = num(g, {"servo_model_sim", "armature"});
    s.foot_radius = num(g, {"leg_chain", "foot_radius", "value"});
    s.foot_center_z = need(g, {"collision", "foot", "center_in_tibia_frame"})[2].as<double>();
    s.shin_from_z = need(g, {"collision", "shin", "from_in_tibia_frame"})[2].as<double>();
    s.shin_to_z = need(g, {"collision", "shin", "to_in_tibia_frame"})[2].as<double>();
    s.mass_torso = num(g, {"links", "torso", "mass"});
    s.mass_coxa = num(g, {"links", "coxa_L", "mass"});
    s.mass_femur = num(g, {"links", "femur_L", "mass"});
    s.mass_tibia = num(g, {"links", "tibia_L", "mass"});
    for (const auto& e : need(g, {"electronics"}))
        if (e["name"].as<std::string>() == "battery_2S") s.mass_battery = e["mass"].as<double>();
    return s;
}

int RobotSpec::leg_index(const std::string& name) const {
    for (size_t i = 0; i < legs.size(); ++i)
        if (legs[i].name == name) return static_cast<int>(i);
    return -1;
}

Vec3 RobotSpec::fk(int leg, Joints q) const {
    const double l = legs[leg].lateral;
    const double a = q.q2, b = q.q2 + q.q3;   // femur direction, tibia direction is (sin b, -cos b)
    const double px = femur_axis_x + femur_len * std::cos(a) + tibia_len * std::sin(b);
    const double pz = femur_axis_z + femur_len * std::sin(a) - tibia_len * std::cos(b);
    const double c = std::cos(q.q1), s = std::sin(q.q1);
    return {c * px - s * l, s * px + c * l, pz};
}

std::optional<Joints> RobotSpec::ik(int leg, Vec3 f) const {
    const double l = legs[leg].lateral, Lf = femur_len, Lt = tibia_len;
    const double u2 = f.x * f.x + f.y * f.y - l * l;
    if (u2 < 0) return std::nullopt;                   // foot closer to the hip axis than its plane
    const double u = std::sqrt(u2);
    const double r = u - femur_axis_x, h = f.z - femur_axis_z;
    const double s3 = (r * r + h * h - Lf * Lf - Lt * Lt) / (2 * Lf * Lt);
    if (s3 < -1 || s3 > 1) return std::nullopt;        // too far or too close
    const double q3 = std::asin(s3);
    return Joints{std::atan2(f.y, f.x) - std::atan2(l, u),
                  std::atan2(h, r) - std::atan2(-Lt * std::cos(q3), Lf + Lt * s3), q3};
}

int RobotSpec::check_limits(Joints q, double m) const {
    if (q.q1 < coxa_min || q.q1 > coxa_max) return 1;
    if (q.q2 < femur_min + m || q.q2 > femur_max - m) return 2;
    if (q.q3 < tibia_min + m || q.q3 > tibia_max - m) return 3;
    // Tibia interval allowed at this femur angle: on a table row, or the overlap of the two neighbouring rows.
    const size_t n = table_femur.size();
    const double eps = 1e-9;
    if (q.q2 < table_femur.front() - eps || q.q2 > table_femur.back() + eps) return 2;
    double lo = 0, hi = 0;
    bool found = false;
    for (size_t i = 0; i < n && !found; ++i)
        if (std::fabs(q.q2 - table_femur[i]) <= eps) { lo = table_tibia_min[i]; hi = table_tibia_max[i]; found = true; }
    for (size_t i = 0; i + 1 < n && !found; ++i)
        if (q.q2 > table_femur[i] && q.q2 < table_femur[i + 1]) {
            lo = std::fmax(table_tibia_min[i], table_tibia_min[i + 1]);
            hi = std::fmin(table_tibia_max[i], table_tibia_max[i + 1]);
            found = true;
        }
    if (!found) return 2;
    return (q.q3 < lo + m || q.q3 > hi - m) ? 3 : 0;
}

Vec3 RobotSpec::leg_to_body(int leg, Vec3 p) const {
    const Leg& L = legs[leg];
    const double c = std::cos(L.yaw), s = std::sin(L.yaw);
    return {L.hip_x + c * p.x - s * p.y, L.hip_y + s * p.x + c * p.y, p.z};
}

Vec3 RobotSpec::body_to_leg(int leg, Vec3 p) const {
    const Leg& L = legs[leg];
    const double dx = p.x - L.hip_x, dy = p.y - L.hip_y, c = std::cos(L.yaw), s = std::sin(L.yaw);
    return {c * dx + s * dy, -s * dx + c * dy, p.z};
}

Vec3 RobotSpec::nominal_foot(int leg, double femur_height) const {
    return {femur_axis_x + nominal_reach, legs[leg].lateral, femur_axis_z - femur_height};
}

}  // namespace hx
