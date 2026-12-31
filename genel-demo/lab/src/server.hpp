// hexlab gui: a small web server on this computer. The page it serves is the Lab with a mouse:
// change the robot, the gait or the floor, press Run, and watch the 3D robot and the plots.
#pragma once
#include <string>

#include "lab.hpp"

namespace hx {

// Blocks until the program is stopped. Only this computer can connect unless `everyone` is true.
int serve_gui(const RobotSpec& spec, const LabFiles& files, const std::string& scenarios_dir, const std::string& web_dir,
              int port, bool everyone);

}  // namespace hx
