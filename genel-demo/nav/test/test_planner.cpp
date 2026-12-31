// Planner tests. Every expected number is worked out by hand in the comment above it.
#include <gtest/gtest.h>

#include <cmath>

#include "cost.hpp"
#include "grid.hpp"
#include "planner.hpp"

using namespace nav;

namespace {
// Flat price 1 per metre, no extra for rough ground, no climb price, no turn price, no slope or step limits:
// energy = length unless a test says otherwise.
EnergyModel plain() {
    return EnergyModel::parse("{flat_per_m: 1, rough_factor: 1, climb_per_m: 0, max_step_m: 100, max_slope_deg: 90, turn_per_deg: 0,"
                              " slope_factor: [[0, 1], [90, 1]]}");
}
}  // namespace

// 3x3 empty map, cell 1 m, from (0,0) to (2,2): go diagonal twice. Length 2 * sqrt(2) = 2.8284, 3 squares.
TEST(Planner, DiagonalAcrossAnEmptyMap) {
    Grid g = Grid::from_rows({"...", "...", "..."}, 1.0);
    Path p = plan(g, plain(), {0, 0}, {2, 2}, Mode::Shortest);
    ASSERT_TRUE(p.found);
    EXPECT_EQ(p.cells.size(), 3u);
    EXPECT_NEAR(p.length, 2.0 * std::sqrt(2.0), 1e-9);
}

// Wall in the middle column with the only gap in the bottom row, from (0,0) to (2,0).
// Down 2, right 2, up 2 = 6 moves of 1 m. A diagonal shortcut would cut the corner of the wall, so it is not allowed.
TEST(Planner, WallForcesTheWayThroughTheGap) {
    Grid g = Grid::from_rows({".#.", ".#.", "..."}, 1.0);
    Path p = plan(g, plain(), {0, 0}, {2, 0}, Mode::Shortest);
    ASSERT_TRUE(p.found);
    EXPECT_EQ(p.cells.size(), 7u);
    EXPECT_NEAR(p.length, 6.0, 1e-9);
}

// A straight line of 6 squares of 0.5 m: 5 moves * 0.5 m = 2.5 m. Flat price 10 per metre: 2.5 * 10 = 25.
TEST(Planner, EnergyOfAStraightFlatLine) {
    Grid g = Grid::from_rows({"......"}, 0.5);
    EnergyModel e = EnergyModel::parse("{flat_per_m: 10, rough_factor: 2.5, climb_per_m: 0, max_step_m: 1, max_slope_deg: 90,"
                                       " turn_per_deg: 0, slope_factor: [[0, 1]]}");
    Path p = plan(g, e, {0, 0}, {5, 0}, Mode::Energy);
    ASSERT_TRUE(p.found);
    EXPECT_NEAR(p.length, 2.5, 1e-9);
    EXPECT_NEAR(p.energy, 25.0, 1e-9);
}

// 5x3 map, cell 1 m, start (0,1), goal (4,1), the middle row has 3 rough squares in the middle. Flat 1 per m, rough factor 5.
// A move between a flat and a rough square costs the average factor (1+5)/2 = 3 per m.
// Straight: 3 + 5 + 5 + 3 = 16, length 4.
// Round the top: diagonal up (1.4142), 2 flat moves (2), diagonal down (1.4142) = 4.8284 m, all flat: energy 4.8284.
TEST(Planner, CheapestEnergyPathGoesRoundTheRoughStrip) {
    Grid g = Grid::from_rows({".....", ".~~~.", "....."}, 1.0);
    EnergyModel e = EnergyModel::parse("{flat_per_m: 1, rough_factor: 5, climb_per_m: 0, max_step_m: 100, max_slope_deg: 90,"
                                       " turn_per_deg: 0, slope_factor: [[0, 1]]}");
    Path sp = plan(g, e, {0, 1}, {4, 1}, Mode::Shortest);
    Path ch = plan(g, e, {0, 1}, {4, 1}, Mode::Energy);
    ASSERT_TRUE(sp.found && ch.found);
    EXPECT_NEAR(sp.length, 4.0, 1e-9);
    EXPECT_NEAR(sp.energy, 16.0, 1e-9);
    EXPECT_NEAR(ch.length, 2.0 + 2.0 * std::sqrt(2.0), 1e-9);
    EXPECT_NEAR(ch.energy, 2.0 + 2.0 * std::sqrt(2.0), 1e-9);
}

// A goal inside a wall cannot be reached.
TEST(Planner, GoalInsideAWallHasNoPath) {
    Grid g = Grid::from_rows({"...", ".#.", "..."}, 1.0);
    EXPECT_FALSE(plan(g, plain(), {0, 0}, {1, 1}, Mode::Shortest).found);
}

// A wall that closes the map in two halves: no path, in both modes.
TEST(Planner, ClosedWallHasNoPath) {
    Grid g = Grid::from_rows({".#.", ".#.", ".#."}, 1.0);
    EXPECT_FALSE(plan(g, plain(), {0, 0}, {2, 2}, Mode::Shortest).found);
    EXPECT_FALSE(plan(g, plain(), {0, 0}, {2, 2}, Mode::Energy).found);
}

// Unknown squares are not walkable: the only way to the goal crosses an unknown square, so there is no path.
TEST(Planner, UnknownSquaresAreNotWalkedOn) {
    Grid g = Grid::from_rows({".?."}, 1.0);
    EXPECT_FALSE(plan(g, plain(), {0, 0}, {2, 0}, Mode::Shortest).found);
}

// Turning costs energy. 3x3 map, flat 1 per m, turn price 10 per degree. From (0,0) to (2,2):
// the diagonal never turns: 2.8284. The L-shaped way turns 90 degrees once: 4 m + 900 = 904. The planner must take the diagonal.
TEST(Planner, TurnPriceKeepsThePathStraight) {
    Grid g = Grid::from_rows({"...", "...", "..."}, 1.0);
    EnergyModel e = EnergyModel::parse("{flat_per_m: 1, rough_factor: 1, climb_per_m: 0, max_step_m: 100, max_slope_deg: 90,"
                                       " turn_per_deg: 10, slope_factor: [[0, 1]]}");
    Path p = plan(g, e, {0, 0}, {2, 2}, Mode::Energy);
    ASSERT_TRUE(p.found);
    EXPECT_NEAR(p.energy, 2.0 * std::sqrt(2.0), 1e-9);
}

// --- heights (2.5D) ---

// Two moves of 1 m, each rising 1 m (45 degrees). Slope factor is 1 at 0 degrees and 3 at 45 degrees, so each move is
// 1 m * 1 per m * 3 = 3, climb price 0. Total 6.
TEST(Heights, SteepSlopeCostsTheSlopeFactor) {
    Grid g = Grid::from_rows({"..."}, 1.0);
    g.set_elevation(1, 0, 1.0);
    g.set_elevation(2, 0, 2.0);
    EnergyModel e = EnergyModel::parse("{flat_per_m: 1, rough_factor: 1, climb_per_m: 0, max_step_m: 100, max_slope_deg: 60,"
                                       " turn_per_deg: 0, slope_factor: [[0, 1], [45, 3]]}");
    Path p = plan(g, e, {0, 0}, {2, 0}, Mode::Energy);
    ASSERT_TRUE(p.found);
    EXPECT_NEAR(p.energy, 6.0, 1e-9);
}

// A rise of 0.2 m over a 1 m move, slope factor 1 everywhere, climb price 100 per metre of height:
// up: 1 (walking) + 100 * 0.2 = 21. Back down the same slope: no climb price, 1.
TEST(Heights, ClimbingCostsEnergyGoingDownDoesNot) {
    Grid g = Grid::from_rows({".."}, 1.0);
    g.set_elevation(1, 0, 0.2);
    EnergyModel e = EnergyModel::parse("{flat_per_m: 1, rough_factor: 1, climb_per_m: 100, max_step_m: 100, max_slope_deg: 90,"
                                       " turn_per_deg: 0, slope_factor: [[0, 1], [90, 1]]}");
    EXPECT_NEAR(plan(g, e, {0, 0}, {1, 0}, Mode::Energy).energy, 21.0, 1e-9);
    EXPECT_NEAR(plan(g, e, {1, 0}, {0, 0}, Mode::Energy).energy, 1.0, 1e-9);
}

// A step of 1 m is higher than max_step_m 0.5 m: the only way is blocked, so no path (in both modes).
TEST(Heights, AStepHigherThanTheRobotCanClimbBlocksThePath) {
    Grid g = Grid::from_rows({".."}, 1.0);
    g.set_elevation(1, 0, 1.0);
    EnergyModel e = EnergyModel::parse("{flat_per_m: 1, rough_factor: 1, climb_per_m: 0, max_step_m: 0.5, max_slope_deg: 90,"
                                       " turn_per_deg: 0, slope_factor: [[0, 1]]}");
    EXPECT_FALSE(plan(g, e, {0, 0}, {1, 0}, Mode::Shortest).found);
    EXPECT_FALSE(plan(g, e, {0, 0}, {1, 0}, Mode::Energy).found);
}

// 5x3 map, cell 1 m, a hill of 0.3 m on the 3 middle squares of the middle row, climb price 10 per metre, slope factor 1.
// Straight (0,1) to (4,1): up 0.3 costs 1 + 10 * 0.3 = 4, then 1, 1, then down 1 = 7, length 4.
// Round the hill: 4.8284 m, no climbing: 4.8284. The shortest path goes over, the cheapest goes round.
TEST(Heights, CheapestPathGoesRoundAHillTheShortestGoesOver) {
    Grid g = Grid::from_rows({".....", ".....", "....."}, 1.0);
    for (int c = 1; c <= 3; ++c) g.set_elevation(c, 1, 0.3);
    EnergyModel e = EnergyModel::parse("{flat_per_m: 1, rough_factor: 1, climb_per_m: 10, max_step_m: 100, max_slope_deg: 90,"
                                       " turn_per_deg: 0, slope_factor: [[0, 1], [90, 1]]}");
    Path sp = plan(g, e, {0, 1}, {4, 1}, Mode::Shortest);
    Path ch = plan(g, e, {0, 1}, {4, 1}, Mode::Energy);
    EXPECT_NEAR(sp.length, 4.0, 1e-9);
    EXPECT_NEAR(sp.energy, 7.0, 1e-9);
    EXPECT_NEAR(ch.length, 2.0 + 2.0 * std::sqrt(2.0), 1e-9);
    EXPECT_NEAR(ch.energy, 2.0 + 2.0 * std::sqrt(2.0), 1e-9);
}

// Heights are read from digit rows: '3' with a unit of 0.01 m is 0.03 m; '.' is 0.
TEST(Heights, DigitRowsBecomeMetres) {
    Grid g = Grid::from_rows({"..."}, 1.0);
    g.set_height_unit(0.01);
    g.apply_height_rows({".39"});
    EXPECT_NEAR(g.elevation(0, 0), 0.0, 1e-12);
    EXPECT_NEAR(g.elevation(1, 0), 0.03, 1e-12);
    EXPECT_NEAR(g.elevation(2, 0), 0.09, 1e-12);
}
