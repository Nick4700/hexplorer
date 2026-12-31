// Lab prices: run the Lab's own scenarios and write the energy file that hexnav (map and best path) reads.
// Every number in the file is measured in the simulator for the robot in geometry.yaml, except where the file says it is not.
#pragma once
#include <string>

#include "lab.hpp"

namespace hx {

struct PriceReport {
    std::string yaml;   // the energy file
    std::string log;    // what was run and measured, one line each
};

// Uses scenarios_dir/flat_walk.yaml, ramp_climb.yaml, step_climb.yaml and turn_in_place.yaml.
// Throws std::runtime_error if the flat walk does not pass (then nothing else can be measured).
PriceReport lab_prices(const RobotSpec& spec, const LabFiles& files, const std::string& scenarios_dir);

}  // namespace hx
