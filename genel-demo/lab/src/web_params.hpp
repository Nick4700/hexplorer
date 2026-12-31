// What the web page can change, and how its numbers turn into a Scenario (and back).
// The page sends a flat JSON object like {"gait":"tripod","step_length":0.04,"ramp_angle_deg":10}.
#pragma once
#include <map>
#include <string>
#include <vector>

#include "lab.hpp"

namespace hx {

struct Control {
    std::string key, label, unit, group;
    double min, max, step;
};

using Flat = std::map<std::string, std::string>;      // a flat JSON object, values as text

Flat parse_flat_json(const std::string& text);        // throws std::runtime_error on bad input
std::string json_escape(const std::string& s);

// The sliders, in screen order. Limits are only for the screen; the Lab accepts any number.
const std::vector<Control>& controls();

// Apply one page value to a scenario. ramp_angle_deg = 0 or step_up_height = 0 means "no ramp" / "no step".
// Returns false for an unknown key.
bool set_value(Scenario& s, const std::string& key, double value);

// The scenario with every value the page changes, in JSON, with the yaml defaults filled in (friction, body height, every design value in the
// page's units). Design keys are sent back as "d_<key>".
std::string scenario_json(const RobotSpec& spec, const Scenario& s, const std::vector<DesignValue>& yaml_design);

// A preset plus the page's values. Throws on a number it cannot read.
Scenario scenario_from(const Scenario& preset, const Flat& values);

// What the robot looks like, from geometry.yaml (with the page's design what-ifs): plates, electronics boxes, foot ball. For the 3D view.
std::string shape_json(const std::string& geometry_yaml, const Design& design);

std::string trace_json(const Trace& t);
std::string result_json(const Scenario& s, const Result& r);

}  // namespace hx
