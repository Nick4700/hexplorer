// "Change only the YAML" tests: a design change must change the result with no code change.
#include <gtest/gtest.h>

#include <cmath>
#include <fstream>

#include "cost.hpp"
#include "grid.hpp"
#include "planner.hpp"
#include "range_source.hpp"

using namespace nav;

// Same hill as in the planner test (0.3 m on 3 squares in the middle row, cell 1 m, start (0,1), goal (4,1)).
// Climb price 0: the straight way (4 m, no extra) is cheapest. Climb price 10: straight costs 7, the way round (4.83 m) costs 4.83.
// Only the YAML text differs.
TEST(YamlDriven, ChangingOnlyTheClimbPriceChangesTheChosenPath) {
    Grid g = Grid::from_rows({".....", ".....", "....."}, 1.0);
    for (int c = 1; c <= 3; ++c) g.set_elevation(c, 1, 0.3);
    const char* a = "{flat_per_m: 1, rough_factor: 1, climb_per_m: 0, max_step_m: 100, max_slope_deg: 90, turn_per_deg: 0, slope_factor: [[0, 1]]}";
    const char* b = "{flat_per_m: 1, rough_factor: 1, climb_per_m: 10, max_step_m: 100, max_slope_deg: 90, turn_per_deg: 0, slope_factor: [[0, 1]]}";
    EXPECT_NEAR(plan(g, EnergyModel::parse(a), {0, 1}, {4, 1}, Mode::Energy).length, 4.0, 1e-9);
    EXPECT_NEAR(plan(g, EnergyModel::parse(b), {0, 1}, {4, 1}, Mode::Energy).length, 2.0 + 2.0 * std::sqrt(2.0), 1e-9);
}

// A missing key in the energy file is named in the error.
TEST(YamlDriven, MissingEnergyKeyIsNamed) {
    try {
        EnergyModel::parse("{flat_per_m: 1}");
        FAIL() << "should have thrown";
    } catch (const std::exception& e) {
        EXPECT_NE(std::string(e.what()).find("rough_factor"), std::string::npos);
    }
}

// The ToF ring is read from geometry.yaml: it has 7 sensors, and the one that looks down at the floor is skipped, so 6 beams.
// The front sensors point along +x (angle 0), the left ones along +y (90 degrees).
TEST(YamlDriven, TofRingBeamsComeFromGeometryYaml) {
    SensorProfile p = SensorProfile::load(std::string(HEXNAV_DIR) + "/config/sensors.yaml", "tof_ring",
                                          std::string(HEXNAV_REPO_ROOT) + "/geometry/geometry.yaml");
    EXPECT_EQ(p.beams.size(), 6u);
    EXPECT_NEAR(p.beams[0].angle, 0.0, 1e-9);
    EXPECT_NEAR(p.max_range, 1.2, 1e-9);
}
