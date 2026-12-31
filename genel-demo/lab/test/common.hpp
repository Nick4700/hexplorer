// Shared by the tests: the real robot files from the repo (no copies).
#pragma once
#include <string>

#include "lab.hpp"
#include "robot_spec.hpp"
#include "scenario.hpp"

inline const hx::RobotSpec& spec() {
    static const hx::RobotSpec s = hx::RobotSpec::load(std::string(HEXLAB_REPO_ROOT) + "/geometry/geometry.yaml");
    return s;
}
inline hx::LabFiles files() {
    return {std::string(HEXLAB_REPO_ROOT) + "/geometry/geometry.yaml", std::string(HEXLAB_REPO_ROOT) + "/geometry/models/hexplorer.xml"};
}
inline hx::Scenario scenario(const std::string& name) { return hx::Scenario::load(std::string(HEXLAB_SCENARIOS) + "/" + name + ".yaml"); }
