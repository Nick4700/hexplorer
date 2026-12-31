// The robot design numbers in geometry.yaml that the Lab can try "what if" on: servo, leg lengths, joint limits, masses.
// The yaml file itself is never written. A what-if is a small map  key -> value (SI units)  applied on top of it.
#pragma once
#include <map>
#include <string>
#include <vector>

namespace YAML { class Node; }

namespace hx {

using Design = std::map<std::string, double>;     // key -> value in SI (m, rad, kg, N*m)

struct DesignItem {
    std::string key, label, unit, group;
    double scale;                 // value shown on the page * scale = SI value
    double min, max, step;        // slider limits, in the page's unit
};

const std::vector<DesignItem>& design_items();
bool design_known(const std::string& key);

struct DesignValue { std::string key; double si; std::string status; std::string note; };   // what the yaml says today
std::vector<DesignValue> design_defaults(const std::string& geometry_yaml);

// Change the numbers in an already loaded yaml (RobotSpec::load does this). Throws on an unknown key.
void apply_design(YAML::Node& g, const Design& design);

}  // namespace hx
