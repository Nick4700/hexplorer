#include "yaml_check.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <cstdio>

#include "design.hpp"

namespace hx {
namespace {

constexpr double kGravity = 9.81, kMargin = 5 * M_PI / 180;   // keep 5 degrees from the joint limits (the yaml says so)
constexpr double kTorqueSafety = 1.5;                          // the servo should hold the robot with this much to spare

std::string f(const char* fmt, double a = 0, double b = 0, double c = 0, double d = 0) {
    char buf[300];
    std::snprintf(buf, sizeof buf, fmt, a, b, c, d);
    return buf;
}

}  // namespace

std::vector<Claim> check_design(const LabFiles& files, const std::string& scenarios_dir, const Design& whatif) {
    std::vector<Claim> out;
    auto add = [&](const std::string& key, const std::string& what, bool ok, const std::string& detail) { out.push_back({key, what, ok, detail}); };

    YAML::Node g = YAML::LoadFile(files.geometry_yaml);
    apply_design(g, whatif);
    const RobotSpec spec = RobotSpec::load(files.geometry_yaml, whatif);

    // 1. The model file is made from this yaml.
    const auto stale = model_mismatches(files);
    if (stale.empty()) add("hexplorer.xml", "the model file was generated from this geometry.yaml", true, "every number matches");
    for (const auto& line : stale) add(line.substr(0, line.find(':')), "the model file was generated from this geometry.yaml", false, line.substr(line.find(':') + 2));

    // 2. The masses add up. torso (with its electronics) + 6 legs of coxa + femur + tibia = mass_total.
    const double sum = spec.mass_torso + 6 * (spec.mass_coxa + spec.mass_femur + spec.mass_tibia);
    add("mass_total", "the link masses add up to mass_total", std::fabs(sum - spec.mass_total) <= 0.005 * spec.mass_total,
        f("links add up to %.4f kg, mass_total says %.4f kg", sum, spec.mass_total));

    // 3. The robot can stand at the heights the yaml promises, with every joint 5 degrees inside its limit.
    const auto range = g["operating_envelope"]["femur_axis_height_range"]["value"];
    const double heights[3] = {range[0].as<double>(), spec.nominal_height, range[1].as<double>()};
    const char* names[3] = {"lowest", "nominal", "tallest"};
    for (int h = 0; h < 3; ++h) {
        std::string bad;
        for (size_t l = 0; l < spec.legs.size() && bad.empty(); ++l) {
            const auto q = spec.ik(static_cast<int>(l), spec.nominal_foot(static_cast<int>(l), heights[h]));
            if (!q) bad = spec.legs[l].name + " cannot reach the ground";
            else if (spec.check_limits(*q, kMargin) != 0) bad = spec.legs[l].name + " joint " + std::to_string(spec.check_limits(*q, kMargin)) + " is out of its limit (or within 5 deg of it)";
        }
        add("operating_envelope.femur_axis_height_range", std::string("can stand at the ") + names[h] + " body height",
            bad.empty(), bad.empty() ? f("%.1f mm: all 6 legs inside their limits", heights[h] * 1000) : f("%.1f mm: ", heights[h] * 1000) + bad);
    }

    // 4. The servo can hold the robot. Walking on a tripod, 3 feet carry the weight; each foot's load times its distance from the femur axis
    //    is the torque on that femur servo: (m * g / 3) * reach.
    const double hold = spec.mass_total * kGravity / 3 * spec.nominal_reach;
    add("servo.stall_torque", "the servo holds the robot on 3 legs with 1.5x to spare", spec.stall_torque >= kTorqueSafety * hold,
        f("needs %.4f N*m (x1.5 = %.4f), servo gives %.4f N*m", hold, kTorqueSafety * hold, spec.stall_torque));

    // 5. The reach limit the yaml names for the torque is consistent with it.
    const double max_reach = g["operating_envelope"]["max_stance_reach_for_torque"]["value"].as<double>();
    add("operating_envelope.max_stance_reach_for_torque", "the nominal stance reach is inside the reach the servo allows",
        spec.nominal_reach <= max_reach && spec.mass_total * kGravity / 3 * max_reach <= spec.stall_torque,
        f("nominal %.1f mm, limit %.1f mm, torque at the limit %.4f N*m", spec.nominal_reach * 1000, max_reach * 1000,
          spec.mass_total * kGravity / 3 * max_reach));

    // 6. The coupled femur/tibia table stays inside the single-joint limits.
    bool table_ok = true;
    for (size_t i = 0; i < spec.table_femur.size(); ++i)
        table_ok = table_ok && spec.table_femur[i] >= spec.femur_min - 1e-9 && spec.table_femur[i] <= spec.femur_max + 1e-9 &&
                   spec.table_tibia_min[i] >= spec.tibia_min - 1e-9 && spec.table_tibia_max[i] <= spec.tibia_max + 1e-9;
    add("joint_limits.coupled_femur_tibia", "the femur/tibia table lies inside the femur and tibia limits", table_ok,
        f("femur limits %.0f..%.0f deg, tibia limits %.0f..%.0f deg", spec.femur_min * 180 / M_PI, spec.femur_max * 180 / M_PI,
          spec.tibia_min * 180 / M_PI, spec.tibia_max * 180 / M_PI));

    if (scenarios_dir.empty()) return out;

    // 7-9. The simulation keeps the promises.
    auto sim = [&](const std::string& file) { Scenario s = Scenario::load(scenarios_dir + "/" + file); s.design = whatif; return s; };
    {
        const Result r = run_scenario(files, sim("stand.yaml"));
        add("servo.stall_torque", "the robot stands up in the simulation", r.pass,
            r.pass ? f("body drifts %.1f mm, tilts %.1f deg", r.end_x * 1000, r.tilt_max_deg) : "failed: " + r.reasons.front());
    }
    {
        const Result r = run_scenario(files, sim("flat_walk.yaml"));
        const bool ok = r.pass && std::fabs(r.speed - r.predicted_speed) <= 0.10 * std::fabs(r.predicted_speed);
        add("leg_chain", "the simulated walk matches the gait maths within 10%", ok,
            r.pass ? f("walks %.1f mm/s, the maths says %.1f mm/s", r.speed * 1000, r.predicted_speed * 1000) : "failed: " + r.reasons.front());
    }
    {
        const double low_step = g["operating_envelope"]["step_height_capability"]["value"][0].as<double>();
        Scenario s = sim("step_climb.yaml");
        s.steps.at(0).height = low_step;
        const Result r = run_scenario(files, s);
        add("operating_envelope.step_height_capability", "it climbs the lower step height the yaml promises", r.pass,
            r.pass ? f("a %.0f mm step is climbed, tilt up to %.1f deg", low_step * 1000, r.tilt_max_deg)
                   : f("a %.0f mm step fails: ", low_step * 1000) + r.reasons.front());
    }
    return out;
}

}  // namespace hx
