// Kinematics: where the foot is for given joint angles, and back.
#include <gtest/gtest.h>

#include "common.hpp"

using namespace hx;

TEST(RobotSpec, ReadsSixLegsInTwoTripods) {
    EXPECT_EQ(spec().legs.size(), 6u);                 // a hexapod
    int in_a = 0;
    for (const Leg& l : spec().legs) in_a += l.tripod_a;
    EXPECT_EQ(in_a, 3);                                // three legs per tripod group
}

TEST(Kinematics, ZeroPoseIsLegStraightOutAndTibiaDown) {
    // All angles 0: femur horizontal, tibia pointing straight down (geometry.yaml, leg_chain.zero_pose).
    const RobotSpec& s = spec();
    const Vec3 foot = s.fk(0, {0, 0, 0});
    EXPECT_NEAR(foot.x, s.femur_axis_x + s.femur_len, 1e-9);   // out along the femur
    EXPECT_NEAR(foot.y, s.legs[0].lateral, 1e-9);              // the leg plane's sideways offset
    EXPECT_NEAR(foot.z, s.femur_axis_z - s.tibia_len, 1e-9);   // down by the tibia length
}

TEST(Kinematics, IkThenFkReturnsTheSameFoot) {
    const RobotSpec& s = spec();
    for (int leg = 0; leg < 6; ++leg) {
        const Vec3 want = s.nominal_foot(leg, s.nominal_height);
        auto q = s.ik(leg, want);
        ASSERT_EQ(q.has_value(), true);
        const Vec3 got = s.fk(leg, *q);
        EXPECT_NEAR(got.x, want.x, 1e-9);
        EXPECT_NEAR(got.y, want.y, 1e-9);
        EXPECT_NEAR(got.z, want.z, 1e-9);
    }
}

TEST(Kinematics, FootOneMetreAwayIsUnreachable) {
    // The whole leg is only femur + tibia long (a few cm).
    EXPECT_EQ(spec().ik(0, {1.0, 0, 0}).has_value(), false);
}

TEST(Kinematics, BodyFrameAndLegFrameConvertBack) {
    const RobotSpec& s = spec();
    const Vec3 body = s.leg_to_body(3, {0.05, 0.02, -0.04});
    const Vec3 back = s.body_to_leg(3, body);
    EXPECT_NEAR(back.x, 0.05, 1e-12);
    EXPECT_NEAR(back.y, 0.02, 1e-12);
    EXPECT_NEAR(back.z, -0.04, 1e-12);
}
