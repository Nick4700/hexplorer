// A scenario = one YAML file: robot overrides, gait, terrain, how long to run and what counts as a pass.
#pragma once
#include <array>
#include <string>
#include <vector>

#include "design.hpp"
#include "gait.hpp"

namespace hx {

struct Step { double x = 0.14, height = 0.02; };           // wide step starting x metres in front of the robot
struct Ramp { double x = 0.14, angle_deg = 10; };          // ramp rising from x, angle above the floor
using Wall = std::array<double, 4>;                        // x1 y1 x2 y2, metres

struct Scenario {
    std::string name = "unnamed";
    // robot overrides (on top of geometry.yaml; 0 / negative = "use the yaml")
    double payload_kg = 0;                                 // extra mass on the body
    double mass_scale = 1;                                 // multiplies every body mass
    double stall_torque = -1;                              // servo torque cap, N*m
    Design design;                                         // what-if on geometry.yaml (design.hpp), SI units
    GaitSettings gait;
    // terrain
    double friction = -1;                                  // sliding friction of floor + robot, <0 = model default
    std::vector<Step> steps;
    std::vector<Ramp> ramps;
    std::vector<Wall> walls;
    // run + pass rules
    double seconds = 12;
    double measure_from_x = -1e9;                          // energy is counted from the first moment the body is past this x (default: the steady walking window)
    double min_forward_m = 0.05;                           // body must end at least this far ahead (x)
    double max_tilt_deg = 15;
    double min_speed_ratio = 0;                            // measured speed / gait-maths speed; 0 = ignore (slipping shows up here)
    int max_wall_contacts = -1;                            // <0 = ignore walls

    static Scenario load(const std::string& file);         // throws with the file and key on a mistake
};

// Change one number by its dotted name, e.g. "gait.step_height". Returns false if the name is unknown.
bool set_param(Scenario& s, const std::string& key, double value);
std::vector<std::string> param_names();

}  // namespace hx
