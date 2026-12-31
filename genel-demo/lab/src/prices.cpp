#include "prices.hpp"

#include <cmath>
#include <cstdio>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace hx {
namespace {

constexpr double kGravity = 9.81;
constexpr double kSettle = 0.10;   // m: count energy on a ramp only after the body is this far up it
constexpr double kMinWindow = 0.05;   // m: a window shorter than this is too short to give a price per metre

// Largest value of `key` that still passes, by halving the range 8 times (same method as `hexlab limit`).
// lo must pass; if hi passes too, the limit is at least hi.
double last_pass(const RobotSpec& spec, const LabFiles& files, Scenario base, const std::string& key, double lo, double hi) {
    auto passes = [&](double v) { set_param(base, key, v); return run(spec, files, base).pass; };
    if (!passes(lo)) return lo;
    if (passes(hi)) return hi;
    for (int i = 0; i < 8; ++i) {
        const double mid = (lo + hi) / 2;
        (passes(mid) ? lo : hi) = mid;
    }
    return lo;
}

}  // namespace

PriceReport lab_prices(const RobotSpec& spec, const LabFiles& files, const std::string& dir) {
    PriceReport out;
    std::ostringstream log;
    char buf[300];

    // 1. Flat ground: servo work per metre of walking.
    const Scenario flat = Scenario::load(dir + "/flat_walk.yaml");
    const Result rf = run(spec, files, flat);
    if (!rf.pass || rf.energy_dist_m < kMinWindow) throw std::runtime_error("flat_walk does not pass, so no price can be measured");
    const double flat_per_m = rf.energy_j / rf.energy_dist_m;
    std::snprintf(buf, sizeof buf, "flat walk        %.2f J over %.3f m  ->  flat_per_m %.2f J/m\n", rf.energy_j, rf.energy_dist_m, flat_per_m);
    log << buf;

    // 2. Climbing: lifting the body costs at least mass x gravity per metre of height. This is physics, not a measurement.
    const double climb_per_m = spec.mass_total * kGravity;
    std::snprintf(buf, sizeof buf, "climb price      mass %.3f kg x 9.81  ->  climb_per_m %.2f J per m of height\n", spec.mass_total, climb_per_m);
    log << buf;

    // 3. Slopes: walk up ramps of growing angle. What is left after taking out the climbing is the slope factor.
    Scenario ramp = Scenario::load(dir + "/ramp_climb.yaml");
    if (ramp.ramps.empty()) throw std::runtime_error("ramp_climb.yaml has no ramp");
    ramp.measure_from_x = ramp.ramps[0].x + kSettle;
    std::vector<std::pair<double, double>> table{{0.0, 1.0}};
    for (double angle = 5; angle <= 35; angle += 5) {
        set_param(ramp, "terrain.ramp_angle_deg", angle);
        const Result r = run(spec, files, ramp);
        if (!r.pass || r.energy_dist_m < kMinWindow) {
            std::snprintf(buf, sizeof buf, "ramp %2.0f deg       %s: no price\n", angle, r.pass ? "window too short" : "does not pass");
            log << buf;
            break;
        }
        const double walking = r.energy_j - climb_per_m * std::max(0.0, r.energy_dz_m);
        const double factor = walking / (flat_per_m * r.energy_dist_m);
        table.push_back({angle, factor});
        std::snprintf(buf, sizeof buf, "ramp %2.0f deg       %.2f J over %.3f m, rose %.0f mm  ->  slope factor %.2f\n", angle, r.energy_j,
                      r.energy_dist_m, r.energy_dz_m * 1000, factor);
        log << buf;
    }

    // 4. Limits: the highest step and the steepest ramp that still pass.
    Scenario ramp_limit = Scenario::load(dir + "/ramp_climb.yaml");
    const double max_slope = last_pass(spec, files, ramp_limit, "terrain.ramp_angle_deg", 5, 35);
    const double max_step = last_pass(spec, files, Scenario::load(dir + "/step_climb.yaml"), "terrain.step_height", 0.005, 0.06);
    std::snprintf(buf, sizeof buf, "limits           steepest ramp %.1f deg, highest step %.1f mm\n", max_slope, max_step * 1000);
    log << buf;

    // 5. Turning: servo work per degree while turning on the spot.
    const Result rt = run(spec, files, Scenario::load(dir + "/turn_in_place.yaml"));
    const double turned = std::fabs(rt.energy_yaw_deg);
    double turn_per_deg = 0;
    if (turned > 1.0) {
        turn_per_deg = rt.energy_j / turned;
        std::snprintf(buf, sizeof buf, "turn in place    %.2f J for %.1f deg  ->  turn_per_deg %.3f J/deg\n", rt.energy_j, turned, turn_per_deg);
    } else {
        std::snprintf(buf, sizeof buf, "turn in place    turned only %.1f deg: no price\n", turned);
    }
    log << buf;

    std::ostringstream y;
    y.precision(4);
    y << "# Energy prices MEASURED BY THE LAB (hexlab prices). Unit: joule of servo mechanical work (sum of |torque x joint speed| x time).\n"
      << "# Holding losses (current while standing still) are not in these numbers. Robot: geometry.yaml version " << spec.version
      << ", mass " << spec.mass_total << " kg.\n"
      << "# Made again for a new design with:  build/hexlab prices scenarios <this file>\n"
      << "flat_per_m: " << flat_per_m << "        # measured: tripod walk on flat ground\n"
      << "rough_factor: 2.5       # NOT measured: the Lab has no rough ground yet. Estimate.\n"
      << "climb_per_m: " << climb_per_m << "      # physics: mass x 9.81 (the least work to lift the body one metre)\n"
      << "max_step_m: " << max_step << "       # measured: highest step the tripod walk still climbs (hexlab limit)\n"
      << "max_slope_deg: " << max_slope << "     # measured: steepest ramp it still climbs\n"
      << "turn_per_deg: " << turn_per_deg << "     # measured: turning on the spot, joules per degree\n"
      << "slope_factor:           # measured: [slope in degrees, factor on the flat price], climbing work taken out\n";
    for (const auto& p : table) y << "  - [" << p.first << ", " << p.second << "]\n";
    out.yaml = y.str();
    out.log = log.str();
    return out;
}

}  // namespace hx
