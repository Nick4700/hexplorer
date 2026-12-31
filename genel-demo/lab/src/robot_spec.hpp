// RobotSpec: every robot number the Lab uses, read from geometry.yaml when the program starts.
// Nothing about the robot is written in the C++ code, so a design change is a YAML edit.
#pragma once
#include <array>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace hx {

struct Vec3 { double x = 0, y = 0, z = 0; };
struct Joints { double q1 = 0, q2 = 0, q3 = 0; };

struct Leg {
    std::string name;
    double hip_x = 0, hip_y = 0;   // hip position in the body frame (m)
    double yaw = 0;                // leg frame rotated by this angle about z (rad)
    double lateral = 0;            // foot_lateral_offset (m)
    bool tripod_a = false;
};

struct RobotSpec {
    std::string version;
    std::vector<Leg> legs;              // in leg_order of the yaml
    double femur_axis_x = 0, femur_axis_z = 0, femur_len = 0, tibia_len = 0;
    double coxa_min = 0, coxa_max = 0, femur_min = 0, femur_max = 0, tibia_min = 0, tibia_max = 0;
    std::vector<double> table_femur, table_tibia_min, table_tibia_max;   // coupled femur/tibia table
    double nominal_height = 0, nominal_reach = 0;   // femur axis height above ground, foot reach
    double stall_torque = 0;            // servo, N*m
    double body_length = 0;             // m
    double mass_total = 0;              // kg
    double no_load_speed = 0;           // servo, rad/s
    double servo_kp = 0, servo_armature = 0;   // servo model in the simulation
    double foot_radius = 0;
    double foot_center_z = 0, shin_from_z = 0, shin_to_z = 0;   // in the tibia frame (m), for the collision shapes
    double mass_torso = 0, mass_coxa = 0, mass_femur = 0, mass_tibia = 0, mass_battery = 0;   // kg

    // `design` is a what-if on top of the file (see design.hpp); the file is not changed.
    static RobotSpec load(const std::string& geometry_yaml, const std::map<std::string, double>& design = {});   // throws std::runtime_error with the missing key

    int leg_index(const std::string& name) const;              // -1 if unknown
    std::optional<Joints> ik(int leg, Vec3 foot) const;        // foot in the leg frame -> joint angles
    Vec3 fk(int leg, Joints q) const;
    int check_limits(Joints q, double margin) const;           // 0 ok, 1 coxa, 2 femur, 3 tibia/table
    Vec3 leg_to_body(int leg, Vec3 p) const;
    Vec3 body_to_leg(int leg, Vec3 p) const;
    Vec3 nominal_foot(int leg, double femur_height) const;     // standing foot in the leg frame
};

}  // namespace hx
