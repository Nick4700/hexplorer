// EnergyModel: the price of walking, in energy units. All numbers come from a YAML file (config/energy.yaml).
// A move between two squares costs:  distance x flat price x ground factor x slope factor
//                                    + climb price x height gained + turn price x degrees turned.
// A move is not allowed at all if it climbs more than max_step_m or is steeper than max_slope_deg.
#pragma once
#include <string>
#include <utility>
#include <vector>

#include "grid.hpp"

namespace nav {

struct EnergyModel {
    double flat_per_m = 0;          // one metre on flat, level ground
    double rough_factor = 1;        // rough ground costs this many times more
    double climb_per_m = 0;         // extra price for each metre of height gained (going up only)
    double max_step_m = 1e9;        // the robot cannot climb a single move higher than this
    double max_slope_deg = 90;      // nor a slope steeper than this
    double turn_per_deg = 0;        // turning the body by one degree
    std::vector<std::pair<double, double>> slope_factor;   // (slope in degrees, factor), sorted; up or down counts the same

    static EnergyModel load(const std::string& path);      // throws std::runtime_error naming the missing key
    static EnergyModel parse(const std::string& yaml_text);
    double slope_mult(double slope_deg) const;             // straight lines between the table points, flat outside them
    double smallest_factor() const;                        // the cheapest a metre can ever be, per metre of flat price
};

}  // namespace nav
