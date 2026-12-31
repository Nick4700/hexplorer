// The web page's side of the Lab: what it sends in, and what it gets back.
#include <gtest/gtest.h>

#include "common.hpp"
#include "web_params.hpp"

using namespace hx;

TEST(WebParams, ReadsTheFlatJsonThePageSends) {
    const Flat f = parse_flat_json("{\"gait\": \"wave\", \"step_length\": 0.05}");
    EXPECT_EQ(f.at("gait"), "wave");
    EXPECT_NEAR(std::stod(f.at("step_length")), 0.05, 1e-12);
}

TEST(WebParams, RampAngleZeroTakesTheRampAway) {
    Scenario s = scenario("ramp_climb");               // has one 10 degree ramp
    EXPECT_EQ(s.ramps.size(), 1u);
    Scenario none = scenario_from(s, {{"ramp_angle_deg", "0"}});
    EXPECT_EQ(none.ramps.size(), 0u);
    Scenario steep = scenario_from(s, {{"ramp_angle_deg", "20"}});
    EXPECT_NEAR(steep.ramps[0].angle_deg, 20.0, 1e-12);
}

TEST(WebParams, ANumberTheLabDoesNotKnowIsRefused) {
    EXPECT_THROW(scenario_from(scenario("flat_walk"), {{"banana", "1"}}), std::runtime_error);
}

TEST(WebTrace, HasOneFrameEvery20msAndEndsWhereTheRunEnds) {
    Scenario s = scenario("flat_walk");
    s.seconds = 4;                                      // 4 s / 0.02 s = 200 frames
    Trace tr;
    const Result r = run(spec(), files(), s, &tr);
    EXPECT_EQ(tr.t.size(), 200u);
    EXPECT_EQ(tr.legs.size(), 6u);
    EXPECT_EQ(tr.points[0].size(), 72u);                // 6 legs x 4 points x 3 numbers
    EXPECT_NEAR(tr.body.back()[0], r.end_x, 1e-9);
}
