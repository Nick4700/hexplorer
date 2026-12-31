// Does the robot in geometry.yaml keep the promises that geometry.yaml makes?
// Every check is built from the yaml's own numbers, so when the yaml changes (new servos, longer legs, a heavier battery)
// the checks change with it, and the ones the new design cannot keep fail, by yaml name.
#pragma once
#include <string>
#include <vector>

#include "lab.hpp"

namespace hx {

struct Claim {
    std::string yaml_key;      // where the number lives in geometry.yaml
    std::string what;          // the promise, in words
    bool ok = false;
    std::string detail;        // the numbers behind the verdict
};

// scenarios_dir: folder with stand.yaml, flat_walk.yaml, step_climb.yaml; "" skips the simulation checks.
std::vector<Claim> check_design(const LabFiles& files, const std::string& scenarios_dir, const Design& whatif = {});

}  // namespace hx
