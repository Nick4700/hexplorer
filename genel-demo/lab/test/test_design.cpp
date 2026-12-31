// "What if the design were different?" A what-if changes geometry.yaml's numbers in memory; the file stays as it is.
#include <gtest/gtest.h>

#include "common.hpp"

using namespace hx;

TEST(Design, NoWhatIfMeansTheFileAsItIs) {
    EXPECT_NEAR(RobotSpec::load(files().geometry_yaml).mass_total, 0.812, 1e-9);   // mass_total in geometry.yaml
}

TEST(Design, ABiggerBatteryAddsItsMassToTheRobot) {
    // battery 0.125 kg in the yaml; 0.225 kg is +0.100 kg, so the robot is 0.812 + 0.100 = 0.912 kg.
    const RobotSpec s = RobotSpec::load(files().geometry_yaml, {{"battery_mass", 0.225}});
    EXPECT_NEAR(s.mass_total, 0.912, 1e-9);
    EXPECT_NEAR(s.mass_torso, 0.51869 + 0.100, 1e-9);     // the battery rides on the body
}

TEST(Design, ALongerFemurChangesTheLegMaths) {
    const RobotSpec s = RobotSpec::load(files().geometry_yaml, {{"femur_length", 0.050}});
    EXPECT_NEAR(s.femur_len, 0.050, 1e-12);
    // All angles 0 (leg straight out): foot x = femur_axis_x + femur_len = 0.020 + 0.050 = 0.070 (the tibia hangs straight down).
    EXPECT_NEAR(s.fk(0, {0, 0, 0}).x, 0.070, 1e-9);
}

TEST(Design, AWeakerServoRunsOutOfTorqueInTheSimulation) {
    Scenario s = scenario("flat_walk");
    s.design["servo_stall_torque"] = 0.06;               // yaml has 0.216; the walk needs a femur peak of about 0.10
    const Result r = run_scenario(files(), s);
    EXPECT_EQ(r.pass, false);
    EXPECT_NEAR(r.femur_peak, 0.06, 0.001);              // it can never exceed the cap
    EXPECT_EQ(r.reasons.front(), "torque_limit");
}

TEST(Design, ANonsenseDesignNameIsRefused) {
    EXPECT_THROW(RobotSpec::load(files().geometry_yaml, {{"banana", 1.0}}), std::runtime_error);
}
