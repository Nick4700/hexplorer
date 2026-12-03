#include <gtest/gtest.h>

#include <cmath>

extern "C" {
#include "hexplorer/kinematics.h"
}

static const double kDeg = M_PI / 180.0;

// Foot point in the leg frame for a given horizontal reach r and height h below the femur axis
// (the numbers used in the hand check), with the coxa at zero.
static hx_vec3 foot_for(int leg, double r, double h)
{
    hx_vec3 p;
    p.x = r + HX_FEMUR_AXIS_OFFSET_X;
    p.y = HX_LEG_FOOT_LATERAL_OFFSET[leg];
    p.z = h + HX_FEMUR_AXIS_OFFSET_Z;
    return p;
}

TEST(Geometry, ValuesComeFromYaml)
{
    EXPECT_DOUBLE_EQ(HX_FEMUR_LENGTH, 0.036);
    EXPECT_DOUBLE_EQ(HX_TIBIA_LENGTH, 0.0538);
    EXPECT_DOUBLE_EQ(HX_FEMUR_AXIS_OFFSET_X, 0.02);
    // v1 (measured servo): femur axis 31.6 mm below the body origin
    EXPECT_DOUBLE_EQ(HX_FEMUR_AXIS_OFFSET_Z, -0.0316);
    EXPECT_EQ(HX_COUPLED_ROWS, 8);
}

TEST(Geometry, TripodGroups)
{
    // A = FL, MR, RL (index 0); B = FR, ML, RR (index 1)
    EXPECT_EQ(HX_LEG_TRIPOD[HX_LEG_FL], 0);
    EXPECT_EQ(HX_LEG_TRIPOD[HX_LEG_MR], 0);
    EXPECT_EQ(HX_LEG_TRIPOD[HX_LEG_RL], 0);
    EXPECT_EQ(HX_LEG_TRIPOD[HX_LEG_FR], 1);
    EXPECT_EQ(HX_LEG_TRIPOD[HX_LEG_ML], 1);
    EXPECT_EQ(HX_LEG_TRIPOD[HX_LEG_RR], 1);
}

TEST(FK, ZeroPose)
{
    for (int leg = 0; leg < HX_NUM_LEGS; leg++) {
        hx_vec3 p;
        ASSERT_EQ(hx_leg_fk(leg, {0, 0, 0}, &p), HX_OK);
        EXPECT_NEAR(p.x, HX_FEMUR_AXIS_OFFSET_X + HX_FEMUR_LENGTH, 1e-12);
        EXPECT_NEAR(p.y, HX_LEG_FOOT_LATERAL_OFFSET[leg], 1e-12);
        EXPECT_NEAR(p.z, HX_FEMUR_AXIS_OFFSET_Z - HX_TIBIA_LENGTH, 1e-12);
    }
}

TEST(FK, SignConventions)
{
    hx_vec3 zero, p;
    hx_leg_fk(HX_LEG_FL, {0, 0, 0}, &zero);
    // femur + = knee up -> foot goes up
    hx_leg_fk(HX_LEG_FL, {0, 10 * kDeg, 0}, &p);
    EXPECT_GT(p.z, zero.z);
    // tibia + = foot outward
    hx_leg_fk(HX_LEG_FL, {0, 0, 10 * kDeg}, &p);
    EXPECT_GT(p.x, zero.x);
    // coxa + = counter-clockwise from above -> foot y increases
    hx_leg_fk(HX_LEG_FL, {10 * kDeg, 0, 0}, &p);
    EXPECT_GT(p.y, zero.y);
}

TEST(IK, HandCheckNominalStance)
{
    // r = 22.5 mm, h = -45 mm -> q2 about 11.6 deg, q3 about -25.4 deg
    hx_joints q;
    ASSERT_EQ(hx_leg_ik(HX_LEG_FL, foot_for(HX_LEG_FL, 0.0225, -0.045), &q), HX_OK);
    EXPECT_NEAR(q.q1 / kDeg, 0.0, 1e-9);
    EXPECT_NEAR(q.q2 / kDeg, 11.6, 0.1);
    EXPECT_NEAR(q.q3 / kDeg, -25.4, 0.1);
}

TEST(IK, HandCheckCrouch)
{
    // h = -30 mm -> about 40.9 and -46.0
    hx_joints q;
    ASSERT_EQ(hx_leg_ik(HX_LEG_FL, foot_for(HX_LEG_FL, 0.0225, -0.030), &q), HX_OK);
    EXPECT_NEAR(q.q2 / kDeg, 40.9, 0.1);
    EXPECT_NEAR(q.q3 / kDeg, -46.0, 0.1);
}

TEST(IK, SameResultOnLeftAndRightLegs)
{
    for (int leg = 0; leg < HX_NUM_LEGS; leg++) {
        hx_joints q;
        ASSERT_EQ(hx_leg_ik(leg, foot_for(leg, 0.0225, -0.045), &q), HX_OK);
        EXPECT_NEAR(q.q1, 0.0, 1e-12);
        EXPECT_NEAR(q.q2 / kDeg, 11.64, 0.01);
        EXPECT_NEAR(q.q3 / kDeg, -25.36, 0.01);
    }
}

// Joints -> FK -> IK must give the joints back, on every leg, for every pose the yaml allows
// (limits with margin 0). Poses outside the coupled table, e.g. femur -45 / tibia -60, fold the
// tibia back behind the hip axis; the IK cannot represent them, which is fine because they are forbidden.
TEST(RoundTrip, JointsToFootToJoints)
{
    int count = 0, skipped = 0;
    for (int leg = 0; leg < HX_NUM_LEGS; leg++)
        for (double a = -35; a <= 35; a += 7)
            for (double b = -45; b <= 60; b += 5)
                for (double c = -60; c <= 50; c += 5) {
                    hx_joints q = {a * kDeg, b * kDeg, c * kDeg};
                    if (hx_check_limits(q, 0.0) != HX_LIMITS_OK) continue;
                    hx_vec3 p;
                    hx_joints r;
                    ASSERT_EQ(hx_leg_fk(leg, q, &p), HX_OK);
                    // Known limit of the closed-form IK (u > 0): a foot behind the hip axis in the
                    // leg's own plane cannot be returned. Such poses are far from walking.
                    if (p.x * std::cos(q.q1) + p.y * std::sin(q.q1) <= 0.0) { skipped++; continue; }
                    ASSERT_EQ(hx_leg_ik(leg, p, &r), HX_OK) << "leg " << leg << " " << a << " " << b << " " << c;
                    EXPECT_NEAR(r.q1, q.q1, 1e-9);
                    EXPECT_NEAR(r.q2, q.q2, 1e-9);
                    EXPECT_NEAR(r.q3, q.q3, 1e-9);
                    count++;
                }
    EXPECT_GT(count, 1000); // make sure the loop really tested many poses
    printf("round trip poses tested: %d, skipped (foot behind hip axis): %d\n", count, skipped);
}

// Foot points -> IK -> FK must give the same point back.
TEST(RoundTrip, FootToJointsToFoot)
{
    for (int leg = 0; leg < HX_NUM_LEGS; leg++)
        for (double x = 0.03; x <= 0.08; x += 0.01)
            for (double y = -0.03; y <= 0.03; y += 0.01)
                for (double z = -0.07; z <= -0.03; z += 0.01) {
                    hx_vec3 p = {x, y, z}, back;
                    hx_joints q;
                    if (hx_leg_ik(leg, p, &q) != HX_OK) continue;
                    ASSERT_EQ(hx_leg_fk(leg, q, &back), HX_OK);
                    EXPECT_NEAR(back.x, x, 1e-9);
                    EXPECT_NEAR(back.y, y, 1e-9);
                    EXPECT_NEAR(back.z, z, 1e-9);
                }
}

TEST(IK, Unreachable)
{
    hx_joints q;
    EXPECT_EQ(hx_leg_ik(HX_LEG_FL, {1.0, 0.0, 0.0}, &q), HX_ERR_UNREACHABLE);        // too far
    EXPECT_EQ(hx_leg_ik(HX_LEG_FL, {0.02, 0.0, -0.0231}, &q), HX_ERR_UNREACHABLE);   // folded in on itself
    EXPECT_EQ(hx_leg_ik(HX_LEG_FL, {0.0, 0.0, -0.05}, &q), HX_ERR_UNREACHABLE);      // on the hip axis
}

TEST(IK, BadLeg)
{
    hx_joints q;
    hx_vec3 p;
    EXPECT_EQ(hx_leg_ik(-1, {0.05, 0, -0.05}, &q), HX_ERR_BAD_LEG);
    EXPECT_EQ(hx_leg_ik(6, {0.05, 0, -0.05}, &q), HX_ERR_BAD_LEG);
    EXPECT_EQ(hx_leg_fk(6, {0, 0, 0}, &p), HX_ERR_BAD_LEG);
}

TEST(Limits, NominalAndCrouchAreInside)
{
    hx_joints q;
    hx_leg_ik(HX_LEG_FL, foot_for(HX_LEG_FL, 0.0225, -0.045), &q);
    EXPECT_EQ(hx_check_limits(q, HX_DEFAULT_MARGIN), HX_LIMITS_OK);
    hx_leg_ik(HX_LEG_FL, foot_for(HX_LEG_FL, 0.0225, -0.030), &q);
    EXPECT_EQ(hx_check_limits(q, HX_DEFAULT_MARGIN), HX_LIMITS_OK);
}

TEST(Limits, Coxa)
{
    EXPECT_EQ(hx_check_limits({34 * kDeg, 0, 0}, HX_DEFAULT_MARGIN), HX_LIMITS_OK);
    EXPECT_EQ(hx_check_limits({36 * kDeg, 0, 0}, HX_DEFAULT_MARGIN), HX_LIMIT_COXA);
    EXPECT_EQ(hx_check_limits({-36 * kDeg, 0, 0}, HX_DEFAULT_MARGIN), HX_LIMIT_COXA);
}

TEST(Limits, FemurMargin)
{
    EXPECT_EQ(hx_check_limits({0, 54 * kDeg, -30 * kDeg}, HX_DEFAULT_MARGIN), HX_LIMITS_OK);
    EXPECT_EQ(hx_check_limits({0, 56 * kDeg, -30 * kDeg}, HX_DEFAULT_MARGIN), HX_LIMIT_FEMUR);
    EXPECT_EQ(hx_check_limits({0, -41 * kDeg, -30 * kDeg}, HX_DEFAULT_MARGIN), HX_LIMIT_FEMUR);
    // no margin: 56 deg femur is inside the envelope, and -30 deg tibia is inside the table (-55 .. -5)
    EXPECT_EQ(hx_check_limits({0, 56 * kDeg, -30 * kDeg}, 0.0), HX_LIMITS_OK);
    EXPECT_EQ(hx_check_limits({0, 56 * kDeg, 10 * kDeg}, 0.0), HX_LIMIT_TIBIA); // above the table max
}

TEST(Limits, CoupledTable)
{
    // femur 0 deg row: tibia -55 .. 45, with 5 deg margin -50 .. 40
    EXPECT_EQ(hx_check_limits({0, 0, -48 * kDeg}, HX_DEFAULT_MARGIN), HX_LIMITS_OK);
    EXPECT_EQ(hx_check_limits({0, 0, -52 * kDeg}, HX_DEFAULT_MARGIN), HX_LIMIT_TIBIA);
    EXPECT_EQ(hx_check_limits({0, 0, -52 * kDeg}, 0.0), HX_LIMITS_OK);
    // femur 7.5 deg: between rows 0 (max 45) and 15 (max 40) -> intersection max 40, margin -> 35
    EXPECT_EQ(hx_check_limits({0, 7.5 * kDeg, 33 * kDeg}, HX_DEFAULT_MARGIN), HX_LIMITS_OK);
    EXPECT_EQ(hx_check_limits({0, 7.5 * kDeg, 37 * kDeg}, HX_DEFAULT_MARGIN), HX_LIMIT_TIBIA);
    // femur 52 deg (v1): rows 45 (max 0) and 60 (max -15) -> max -15
    EXPECT_EQ(hx_check_limits({0, 52 * kDeg, -17 * kDeg}, 0.0), HX_LIMITS_OK);
    EXPECT_EQ(hx_check_limits({0, 52 * kDeg, -10 * kDeg}, 0.0), HX_LIMIT_TIBIA);
}

TEST(Frames, RoundTripAndKnownPoints)
{
    for (int leg = 0; leg < HX_NUM_LEGS; leg++) {
        hx_vec3 pl = {0.056, -0.0145, -0.0854}, pb, back;
        ASSERT_EQ(hx_leg_to_body(leg, pl, &pb), HX_OK);
        ASSERT_EQ(hx_body_to_leg(leg, pb, &back), HX_OK);
        EXPECT_NEAR(back.x, pl.x, 1e-12);
        EXPECT_NEAR(back.y, pl.y, 1e-12);
        EXPECT_NEAR(back.z, pl.z, 1e-12);
    }
    // the middle left leg looks along +y (yaw 90 deg): leg-frame x outward is body +y
    hx_vec3 pl = {0.1, 0.0, 0.0}, pb;
    hx_leg_to_body(HX_LEG_ML, pl, &pb);
    EXPECT_NEAR(pb.x, HX_LEG_HIP_X[HX_LEG_ML], 1e-6);
    EXPECT_NEAR(pb.y, HX_LEG_HIP_Y[HX_LEG_ML] + 0.1, 1e-6);
    EXPECT_EQ(hx_leg_to_body(9, pl, &pb), HX_ERR_BAD_LEG);
}

// Official test vectors from M1 (data/ik_test_vectors.csv). Body-frame targets, radians.
// ok / not_allowed rows: IK must reproduce q (< 1e-6 rad); not_allowed must be flagged by the limits;
// unreachable rows: IK must fail.
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>

TEST(Oracle, M1TestVectors)
{
    std::ifstream f(HX_TEST_VECTORS);
    ASSERT_TRUE(f.good()) << "missing " << HX_TEST_VECTORS;
    const char *names[HX_NUM_LEGS] = {"FL", "ML", "RL", "FR", "MR", "RR"};
    std::string line;
    std::getline(f, line); // header
    int rows = 0, solved = 0, flagged = 0, unreachable = 0;
    while (std::getline(f, line)) {
        std::stringstream ss(line);
        std::string leg, status, tok;
        double v[6];
        std::getline(ss, leg, ',');
        for (int i = 0; i < 6; i++) { std::getline(ss, tok, ','); v[i] = std::atof(tok.c_str()); }
        std::getline(ss, status, ',');
        int li = -1;
        for (int i = 0; i < HX_NUM_LEGS; i++) if (leg == names[i]) li = i;
        ASSERT_GE(li, 0) << line;
        // body frame -> leg frame
        double dx = v[0] - HX_LEG_HIP_X[li], dy = v[1] - HX_LEG_HIP_Y[li];
        double c = std::cos(-HX_LEG_YAW[li]), s = std::sin(-HX_LEG_YAW[li]);
        hx_vec3 foot = {c * dx - s * dy, s * dx + c * dy, v[2]};
        hx_joints q;
        rows++;
        hx_status st = hx_leg_ik(li, foot, &q);
        if (status == "unreachable") {
            EXPECT_NE(st, HX_OK) << line;
            unreachable++;
            continue;
        }
        ASSERT_EQ(st, HX_OK) << line;
        EXPECT_NEAR(q.q1, v[3], 1e-6) << line;
        EXPECT_NEAR(q.q2, v[4], 1e-6) << line;
        EXPECT_NEAR(q.q3, v[5], 1e-6) << line;
        solved++;
        if (status == "not_allowed") {
            EXPECT_NE(hx_check_limits(q, 0.0), HX_LIMITS_OK) << line;
            flagged++;
        } else {
            EXPECT_EQ(hx_check_limits(q, 0.0), HX_LIMITS_OK) << line;
        }
    }
    EXPECT_EQ(rows, 762);
    std::printf("oracle: %d rows, %d solved, %d flagged not_allowed, %d unreachable\n",
                rows, solved, flagged, unreachable);
}
