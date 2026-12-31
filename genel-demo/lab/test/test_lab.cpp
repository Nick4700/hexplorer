// The simulation: does the physics robot do what the maths says? (Each run takes about a tenth of a second.)
#include <gtest/gtest.h>

#include "common.hpp"
#include "gait.hpp"

using namespace hx;

TEST(Lab, StandingRobotStaysWhereItIs) {
    const Result r = run(spec(), files(), scenario("stand"));
    EXPECT_EQ(r.pass, true);
    EXPECT_NEAR(r.end_x, 0.0, 0.005);       // no walking commanded, so no more than 5 mm of drift
    EXPECT_NEAR(r.tilt_max_deg, 0.0, 1.0);  // and it stays level
}

TEST(Lab, FlatWalkMatchesTheGaitMaths) {
    // 0.04 m step * 0.5 cycles/s / 0.5 duty = 40 mm/s; accept 10% either way.
    const Result r = run(spec(), files(), scenario("flat_walk"));
    EXPECT_EQ(r.pass, true);
    EXPECT_NEAR(r.speed, 0.040, 0.004);
}

TEST(Lab, LowStepIsClimbedAndTallStepIsNot) {
    Scenario s = scenario("step_climb");
    set_param(s, "terrain.step_height", 0.01);
    EXPECT_EQ(run(spec(), files(), s).pass, true);
    set_param(s, "terrain.step_height", 0.05);      // taller than the leg can lift (step_height_capability is 20-30 mm)
    const Result tall = run(spec(), files(), s);
    EXPECT_EQ(tall.pass, false);
    EXPECT_EQ(tall.reasons.empty(), false);         // and the Lab says why
}

TEST(Lab, HeavierRobotLoadsTheFemurServoMore) {
    Scenario s = scenario("flat_walk");
    const double light = run(spec(), files(), s).femur_peak;
    set_param(s, "robot.payload_kg", 0.4);          // +0.4 kg on a 0.8 kg robot
    EXPECT_EQ(run(spec(), files(), s).femur_peak > light, true);
}

TEST(Lab, WalkingIntoAWallTouchesItAndStopsShortOfIt) {
    const Result r = run(spec(), files(), scenario("wall_ahead"));
    EXPECT_EQ(r.wall_contacts > 0, true);
    EXPECT_EQ(r.end_x < 0.25, true);                // the wall is at x = 0.25 m
}

// --- energy: servo work = sum of |torque x joint speed| x time ---

// A robot that only stands has joint speed 0, so torque x speed = 0: no work (allow 0.05 J for the start-up settling).
TEST(LabEnergy, StandingRobotDoesNoServoWork) {
    const Result r = run(spec(), files(), scenario("stand"));
    EXPECT_NEAR(r.energy_j, 0.0, 0.05);
}

// Going up a 10 degree ramp the body must also be lifted, so each metre costs more work than a metre on flat ground.
TEST(LabEnergy, ClimbingARampCostsMoreWorkPerMetreThanFlatWalking) {
    const Result flat = run(spec(), files(), scenario("flat_walk"));
    Scenario s = scenario("ramp_climb");
    s.measure_from_x = s.ramps[0].x + 0.10;         // count only once the body is on the ramp
    const Result ramp = run(spec(), files(), s);
    ASSERT_TRUE(flat.pass && ramp.pass);
    EXPECT_GT(ramp.energy_j / ramp.energy_dist_m, flat.energy_j / flat.energy_dist_m);
}

// The servos cannot do less work than the gain in height energy: mass x 9.81 x height gained.
// The yaml mass and the model mass can differ a little, so allow 20% below.
TEST(LabEnergy, WorkOnARampIsAtLeastTheHeightEnergyGained) {
    Scenario s = scenario("ramp_climb");
    s.measure_from_x = s.ramps[0].x + 0.10;
    const Result r = run(spec(), files(), s);
    ASSERT_TRUE(r.pass);
    ASSERT_GT(r.energy_dz_m, 0.02);                 // it really went up
    EXPECT_GT(r.energy_j, 0.8 * spec().mass_total * 9.81 * r.energy_dz_m);
}

// A heavier robot (+0.4 kg on 0.8 kg) has more weight to carry, so a metre costs more work.
TEST(LabEnergy, HeavierRobotCostsMoreWorkPerMetre) {
    Scenario s = scenario("flat_walk");
    const Result light = run(spec(), files(), s);
    set_param(s, "robot.payload_kg", 0.4);
    const Result heavy = run(spec(), files(), s);
    EXPECT_GT(heavy.energy_j / heavy.energy_dist_m, light.energy_j / light.energy_dist_m);
}

// The price command measures a flat price above zero and the climb price mass x 9.81, and its ramp table starts at [0, 1].
#include "prices.hpp"
TEST(LabEnergy, PriceFileHasTheMeasuredNumbers) {
    const PriceReport p = lab_prices(spec(), files(), HEXLAB_SCENARIOS);
    EXPECT_NE(p.yaml.find("flat_per_m: "), std::string::npos);
    EXPECT_NE(p.yaml.find("- [0, 1]"), std::string::npos);
    EXPECT_NE(p.yaml.find("climb_per_m: 7.96"), std::string::npos);   // 0.812 kg x 9.81 = 7.966 J per metre of height
}
