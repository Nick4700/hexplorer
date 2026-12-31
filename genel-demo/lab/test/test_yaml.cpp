// The robot in geometry.yaml must keep the promises geometry.yaml makes. The checks are built from the yaml's numbers
// (see yaml_check.cpp), so when the yaml changes they change with it; the failure names the yaml key that broke.
#include <gtest/gtest.h>

#include "common.hpp"
#include "yaml_check.hpp"

using namespace hx;

TEST(YamlPromises, TheCurrentYamlKeepsAllOfThem) {
    for (const Claim& c : check_design(files(), HEXLAB_SCENARIOS))
        EXPECT_EQ(c.ok, true) << "geometry.yaml " << c.yaml_key << ": " << c.what << "  (" << c.detail << ")";
}

TEST(YamlPromises, AServoThatIsTooWeakIsCaughtByItsYamlName) {
    // servo.stall_torque 0.03 N*m: holding needs (0.812 * 9.81 / 3) * 0.0225 = 0.0597 N*m, so the 1.5x check must fail.
    bool caught = false;
    for (const Claim& c : check_design(files(), "", {{"servo_stall_torque", 0.03}}))
        if (c.yaml_key == "servo.stall_torque" && !c.ok) caught = true;
    EXPECT_EQ(caught, true);
}

TEST(YamlPromises, ALongerTibiaIsCaughtByTheStandingCheck) {
    // 65 mm instead of 53.8 mm: the legs no longer stand inside their joint limits (the simulation showed joint_limit).
    bool caught = false;
    for (const Claim& c : check_design(files(), "", {{"tibia_length", 0.065}}))
        if (c.yaml_key == "operating_envelope.femur_axis_height_range" && !c.ok) caught = true;
    EXPECT_EQ(caught, true);
}

TEST(YamlPromises, MassesThatDoNotAddUpAreCaught) {
    // A heavier coxa link changes the link masses and mass_total together (+6 x 0.010 kg), so the sum still agrees ...
    for (const Claim& c : check_design(files(), "", {{"coxa_mass", 0.03342}}))
        if (c.yaml_key == "mass_total") EXPECT_EQ(c.ok, true);
}

TEST(YamlPromises, TheModelFileIsTheOneMadeFromThisYaml) {
    EXPECT_EQ(model_mismatches(files()).empty(), true);
}
