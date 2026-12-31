// Gait maths: which legs swing when, and how far the body moves per step.
#include <gtest/gtest.h>

#include <cmath>

#include "common.hpp"
#include "gait.hpp"

using namespace hx;

namespace {
GaitSettings settings(const std::string& name) {
    GaitSettings g;
    g.name = name;
    g.step_length = 0.04;
    g.step_height = 0.02;
    g.speed = 0.5;
    return g;
}
int swinging(const std::vector<LegTarget>& t) {
    int n = 0;
    for (const LegTarget& l : t) n += l.swing;
    return n;
}
}  // namespace

TEST(Gait, TripodQuarterWayThroughTheCycleOneGroupSwings) {
    // Duty 0.5: group A (offset 0) is on the ground until phase 0.5; group B (offset 0.5) is at phase 0.75 = swing.
    const auto t = leg_targets(spec(), settings("tripod"), 0.25);
    for (const LegTarget& l : t) EXPECT_EQ(l.swing, !spec().legs[l.leg].tripod_a);
}

TEST(Gait, WaveHasExactlyOneLegSwingingAtAnyTime) {
    // Duty 5/6: each leg swings 1/6 of the cycle and the six swings follow each other.
    for (double phase : {0.0, 0.1, 0.3, 0.5, 0.77, 0.95}) EXPECT_EQ(swinging(leg_targets(spec(), settings("wave"), phase)), 1);
}

TEST(Gait, BodySpeedIsStepLengthTimesFrequencyDividedByDuty) {
    // 0.04 m * 0.5 cycles/s / 0.5 duty = 0.04 m/s.
    EXPECT_NEAR(body_speed(spec(), settings("tripod")), 0.04, 1e-12);
}

TEST(Gait, StanceFootSlidesBackByExactlyOneStepLength) {
    // Leg FL (index 0, group A): stance runs from phase 0 to 0.5. The foot moves back by step_length along "forward".
    const GaitSettings g = settings("tripod");
    const auto start = leg_targets(spec(), g, 0.0)[0], end = leg_targets(spec(), g, 0.5)[0];
    const double yaw = spec().legs[0].yaw;
    const double along = (end.foot.x - start.foot.x) * std::cos(yaw) + (end.foot.y - start.foot.y) * -std::sin(yaw);
    EXPECT_NEAR(along, -0.04, 1e-9);
}

TEST(Gait, FootIsLiftedByStepHeightHalfWayThroughTheSwing) {
    // Leg FL swings from phase 0.5 to 1.0; the lift is step_height * sin(pi/2)^1.5 = step_height at phase 0.75.
    const GaitSettings g = settings("tripod");
    const double ground = leg_targets(spec(), g, 0.0)[0].foot.z;
    EXPECT_NEAR(leg_targets(spec(), g, 0.75)[0].foot.z - ground, 0.02, 1e-12);
}
