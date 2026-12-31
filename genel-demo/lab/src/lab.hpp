// The Lab: build the MuJoCo robot, put the scenario's terrain around it, walk, and say what happened.
#pragma once
#include <array>
#include <string>
#include <vector>

#include "robot_spec.hpp"
#include "scenario.hpp"

namespace hx {

// Where things are. Both default to the repo's single copies (geometry/geometry.yaml, geometry/models/hexplorer.xml).
struct LabFiles {
    std::string geometry_yaml;
    std::string model_xml;
};

struct Result {
    bool pass = false;
    std::vector<std::string> reasons;   // why it failed, by name (empty when it passed)
    double end_x = 0, end_y = 0, end_yaw_deg = 0;
    double speed = 0, predicted_speed = 0;      // m/s along the heading, measured vs the gait maths
    double tilt_max_deg = 0;
    double femur_peak = 0, tibia_peak = 0, stall = 0;   // N*m
    double capped_fraction = 0;                 // share of the time some servo sat at its torque cap
    int bad_poses = 0;                          // control ticks with a pose outside the yaml limits
    int wall_contacts = 0;
    double fell_at = -1;                        // s, or -1
    // Energy: mechanical work of all servos, the sum of |torque x joint speed| x time (joule). Holding losses are not included.
    // Measured over the steady walking window, or from scenario.measure_from_x to the end of the run.
    double energy_j = 0;
    double energy_dist_m = 0;       // how far the body moved (x, y) in that window
    double energy_dz_m = 0;         // and how much higher it ended up
    double energy_yaw_deg = 0;      // and how far it turned
    std::vector<std::string> model_notes;       // yaml numbers that the model file holds differently (it is older than the yaml); the Lab followed the yaml
    std::string message;                        // set when the model could not be built
};

// The whole motion of one run, for the web page: one entry per control tick (50 per second).
struct Trace {
    std::vector<std::string> legs;                      // leg names, in the order of every per-leg array below
    std::vector<double> t, phase;                       // s, gait phase 0..1
    std::vector<std::array<double, 3>> body;            // body position x y z (m)
    std::vector<std::array<double, 3>> rpy;             // roll pitch yaw (deg)
    std::vector<std::vector<double>> joints;            // per leg coxa, femur, tibia angle (deg)
    std::vector<std::vector<double>> torque;            // per leg coxa, femur, tibia servo torque (N*m)
    std::vector<std::vector<double>> points;            // per leg 4 points (coxa, femur, tibia, foot tip) x 3, world frame (m)
    std::vector<double> energy;                         // servo work so far (J)
    // World pose of the torso and then every leg's coxa, femur, tibia body: x y z then the quaternion w x y z (7 numbers each, 19 bodies).
    std::vector<std::vector<double>> poses;
};

// Failure names: flipped, blew_up, joint_limit, torque_limit, stuck, too_slow, wall_hit, model_error.
Result run(const RobotSpec& spec, const LabFiles& files, const Scenario& scenario, Trace* trace = nullptr);

// Same, but the robot is geometry.yaml with the scenario's `design` what-ifs applied (the normal way to run a scenario).
Result run_scenario(const LabFiles& files, const Scenario& scenario, Trace* trace = nullptr);

// geometry.yaml numbers that differ from the model file hexplorer.xml, by yaml name (empty = the model file is up to date).
std::vector<std::string> model_mismatches(const LabFiles& files);

std::string describe(const Scenario& s, const Result& r);   // a few readable lines

}  // namespace hx
