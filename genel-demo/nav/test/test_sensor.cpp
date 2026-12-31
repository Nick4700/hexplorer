// Sensor and map-building tests. Numbers worked out by hand above each test.
#include <gtest/gtest.h>

#include <cmath>

#include "occupancy.hpp"
#include "range_source.hpp"

using namespace nav;

namespace {
// One forward beam, no noise, range 0.03 .. 2 m.
SensorProfile one_beam() {
    SensorProfile p;
    p.name = "test";
    p.beams = {Beam{0, 0, 0}};
    p.min_range = 0.03;
    p.max_range = 2.0;
    p.noise_std = 0;
    return p;
}
}  // namespace

// World 12 x 3 squares of 0.1 m; a wall in square column 10 (it starts at x = 10 * 0.1 = 1.0 m).
// The robot is at x = 0.05 m (middle of square 0), so the beam travels 1.0 - 0.05 = 0.95 m.
TEST(Sensor, BeamToAWallIsMeasuredExactly) {
    Grid world = Grid::from_rows({"............", "..........#.", "............"}, 0.1);
    SimulatedRays s(world, one_beam());
    auto r = s.scan(Pose{0.05, 0.15, 0});
    ASSERT_EQ(r.size(), 1u);
    EXPECT_TRUE(r[0].hit);
    EXPECT_NEAR(r[0].range, 0.95, 1e-9);
}

// Same world, no wall: nothing is hit, the reading says "max range" (2.0 m)... the world is 1.2 m wide and outside counts as wall:
// the edge is at x = 1.2, so the beam travels 1.2 - 0.05 = 1.15 m and hits the edge.
TEST(Sensor, TheEdgeOfTheWorldCountsAsAWall) {
    Grid world = Grid::from_rows({"............", "............", "............"}, 0.1);
    SimulatedRays s(world, one_beam());
    auto r = s.scan(Pose{0.05, 0.15, 0});
    EXPECT_TRUE(r[0].hit);
    EXPECT_NEAR(r[0].range, 1.15, 1e-9);
}

// A beam that is shorter than the wall distance: max range 0.5 m, wall at 0.95 m: no hit, range = 0.5.
TEST(Sensor, WallBeyondMaxRangeIsNotSeen) {
    Grid world = Grid::from_rows({"............", "..........#.", "............"}, 0.1);
    SensorProfile p = one_beam();
    p.max_range = 0.5;
    SimulatedRays s(world, p);
    auto r = s.scan(Pose{0.05, 0.15, 0});
    EXPECT_FALSE(r[0].hit);
    EXPECT_NEAR(r[0].range, 0.5, 1e-9);
}

// After the 0.95 m reading above: squares 0..9 on the beam are free (10 squares), square 10 is blocked (1 square).
TEST(Occupancy, OneBeamMakesFreeSquaresAndOneBlockedSquare) {
    Grid world = Grid::from_rows({"............", "..........#.", "............"}, 0.1);
    SimulatedRays s(world, one_beam());
    OccupancyMap m(12, 3, 0.1);
    m.integrate(s.scan(Pose{0.05, 0.15, 0}));
    Grid g = m.to_grid();
    EXPECT_EQ(g.count(State::Blocked), 1);
    EXPECT_EQ(g.count(State::Free), 10);
    EXPECT_EQ(g.state(10, 1), State::Blocked);
    EXPECT_EQ(g.state(5, 1), State::Free);
    EXPECT_EQ(g.state(11, 1), State::Unknown);   // behind the wall: never seen
}

// A 7 x 7 room, 0.1 m squares, wall ring all round: 7*4 - 4 = 24 wall squares. A 360-beam sensor in the middle
// sees all of them (at 0.3 m the beams are 5 mm apart, much finer than a 100 mm square). Inside: 5 x 5 = 25 free squares.
TEST(Occupancy, LidarInTheMiddleOfARoomMapsAllWalls) {
    Grid world = Grid::from_rows({"#######", "#.....#", "#.....#", "#.....#", "#.....#", "#.....#", "#######"}, 0.1);
    SensorProfile p;
    p.name = "ring";
    p.min_range = 0.03;
    p.max_range = 2.0;
    for (int i = 0; i < 360; ++i) p.beams.push_back(Beam{0, 0, i * 3.14159265358979323846 / 180.0});
    SimulatedRays s(world, p);
    OccupancyMap m(7, 7, 0.1);
    m.integrate(s.scan(Pose{0.35, 0.35, 0}));
    Grid g = m.to_grid();
    EXPECT_EQ(g.count(State::Blocked), 24);
    EXPECT_EQ(g.count(State::Free), 25);
}

// The dead-reckoning guess with zero noise is exact: 1 m straight along +x ends at x = 1.
#include "pose.hpp"
TEST(Pose, WalkingStraightWithoutNoiseGoesExactlyThere) {
    DeadReckoning d(Pose{0, 0, 0}, OdometryNoise{0, 0});
    d.move(1.0, 0);
    EXPECT_NEAR(d.pose().x, 1.0, 1e-9);
    EXPECT_NEAR(d.pose().y, 0.0, 1e-9);
}

// A marker at a known place pulls the guess back to it.
TEST(Pose, MarkerFixResetsTheGuess) {
    DeadReckoning d(Pose{0, 0, 0}, OdometryNoise{0.5, 20.0});
    d.move(3.0, 0.3);
    d.marker_fix(Pose{2.0, 1.0, 0.5});
    EXPECT_NEAR(d.pose().x, 2.0, 1e-12);
    EXPECT_NEAR(d.pose().y, 1.0, 1e-12);
}
