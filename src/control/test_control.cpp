// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include <cmath>

#include <gtest/gtest.h>

#include "control/hopper_load.hpp"
#include "control/modes.hpp"
#include "control/motor_mapping.hpp"
#include "control/stall.hpp"


namespace lance::control
{

namespace
{

OperatorRequest askFor(Mode mode, double drive_speed_mps = 0.)
{
    OperatorRequest request;
    request.mode = mode;
    request.command.drive_speed_mps = drive_speed_mps;
    return request;
}

/* Turns LANCE-2's motors and lets a HopperLoad watch. */
class Digging
{
public:
    explicit Digging(double lift)
    {
        this->states.motors[HOPPER_ACTUATOR].position_turns = lift;
        this->hopper.update(this->states);
    }

    /* All of it evenly, the lift from where it is. */
    void move(
        double lift,
        double ahead_m,
        double scoops_m,
        double belt_m,
        double seconds)
    {
        static constexpr double STEP_S = 0.05;
        const int num_steps = static_cast<int>(std::lround(seconds / STEP_S));
        auto& motors = this->states.motors;
        const double lift_step =
            (lift - motors[HOPPER_ACTUATOR].position_turns) / num_steps;

        for (int i = 0; i < num_steps; i++)
        {
            motors[HOPPER_ACTUATOR].position_turns += lift_step;
            const double turns =
                ahead_m / num_steps / LANCE2.tracks.metresPerMotorTurn();
            motors[TRACK_LEFT].position_turns += turns;
            motors[TRACK_RIGHT].position_turns += turns;
            motors[TRENCHER].position_turns +=
                scoops_m / num_steps / LANCE2.trencher.metresPerMotorTurn();
            motors[HOPPER_BELT].position_turns +=
                belt_m / num_steps / LANCE2.hopper_belt.metresPerMotorTurn();
            this->states.stamp_ns += static_cast<int64_t>(STEP_S * 1e9);
            this->hopper.update(this->states);
        }
    }

public:
    const HopperParams params;
    HopperLoad hopper{LANCE2, params};
    MotorStates states;
};

constexpr double UP = 0.5;
constexpr double DOWN = 0.1;  // 7 cm deep

}  // namespace


TEST(Modes, AStopStaysUntilClearedAndChosenAnew)
{
    const ModeParams params;
    ModeKeeper keeper{params};
    OperatorRequest request = askFor(Mode::Teleop, 0.2);
    keeper.hearOperator(request, 0.);
    EXPECT_EQ(keeper.decide(0.).source, Source::Operator);

    request.stop = true;
    keeper.hearOperator(request, 0.05);
    EXPECT_EQ(keeper.decide(0.05).mode, Mode::Stopped);

    request.stop = false;  // letting go of the button isn't enough
    keeper.hearOperator(request, 0.1);
    EXPECT_EQ(keeper.decide(0.1).mode, Mode::Stopped);

    request.clear_stop = true;  // nor is clearing, while teleop is still asked
    keeper.hearOperator(request, 0.15);
    EXPECT_EQ(keeper.decide(0.15).source, Source::Nobody);

    keeper.hearOperator(askFor(Mode::Disabled), 0.2);
    keeper.hearOperator(askFor(Mode::Teleop, 0.2), 0.25);
    EXPECT_EQ(keeper.decide(0.25).source, Source::Operator);
}

TEST(Modes, TeleopStopsWhenTheLinkIsGone)
{
    const ModeParams params;
    ModeKeeper keeper{params};
    keeper.hearOperator(askFor(Mode::Teleop, 0.2), 0.);
    EXPECT_EQ(keeper.decide(0.2).source, Source::Operator);
    EXPECT_EQ(keeper.decide(0.3).source, Source::Nobody);
    EXPECT_FALSE(keeper.decide(0.3).reason.empty());
}

TEST(Modes, AutonomyOutlivesTheLinkButNotItself)
{
    const ModeParams params;
    ModeKeeper keeper{params};
    keeper.hearOperator(askFor(Mode::Autonomy), 0.);
    keeper.hearAutonomy({.drive_speed_mps = 0.1}, 10.);
    EXPECT_EQ(keeper.decide(10.1).source, Source::Autonomy);
    EXPECT_EQ(keeper.decide(10.5).source, Source::Nobody);
}

// Guidebook 16.3.3: nobody may influence the robot while it is autonomous.
TEST(Modes, TheSticksDoNothingInAutonomy)
{
    const ModeParams params;
    ModeKeeper keeper{params};
    keeper.hearOperator(askFor(Mode::Autonomy, 0.4), 0.);
    keeper.hearAutonomy({}, 0.);
    EXPECT_DOUBLE_EQ(keeper.decide(0.01).command.drive_speed_mps, 0.);
}

TEST(MotorMapping, NeverAsksForMoreThanTheRobotCan)
{
    const MappingParams params;
    MotorMapping mapping{LANCE2, params};
    const MotorCommands motors = mapping.map(
        {.drive_speed_mps = 9.,
         .turn_rate_radps = 2.,
         .trencher_speed_mps = 9.},
        {},
        100.);
    EXPECT_LE(
        motors[TRACK_RIGHT].value,
        LANCE2.motors[TRACK_RIGHT].max_rps + 1e-9);
    EXPECT_LT(motors[TRACK_LEFT].value, motors[TRACK_RIGHT].value);
    EXPECT_LE(motors[TRENCHER].value, LANCE2.motors[TRENCHER].max_rps + 1e-9);
}

// lance-2026 #105: the detector never fired.
TEST(StallWatch, FiresWhenAMotorIsHeld)
{
    const StallParams params;
    StallWatch watch{params};
    const MotorCommand sent{MotorMode::Velocity, 80.};

    for (int i = 0; i < 9; i++)
    {
        watch.update(sent, {}, 0.05);
    }

    EXPECT_FALSE(watch.isStalled());
    watch.update(sent, {}, 0.05);
    watch.update(sent, {}, 0.05);
    EXPECT_TRUE(watch.isStalled());
    watch.update(sent, {.velocity_rps = 78.}, 0.05);
    EXPECT_FALSE(watch.isStalled());
}

TEST(HopperLoad, FillsFromTheGroundAndEmptiesOverTheBelt)
{
    Digging digging{UP};
    digging.move(UP, 1., 20., 0., 30.);  // scoops in the air
    EXPECT_NEAR(digging.hopper.loadKg(), 0., 1e-6);

    digging.move(DOWN, 1., 0., 0., 10.);  // down, but the chain stands still
    EXPECT_NEAR(digging.hopper.loadKg(), 0., 1e-6);

    digging.move(DOWN, 1., 20., 0., 30.);
    const double metre_kg = digging.hopper.loadKg();
    EXPECT_NEAR(metre_kg, 1000. * 0.069 * 0.26 * 0.6, 1.);

    digging.move(UP, 0., 0., 0.4, 5.);
    EXPECT_NEAR(digging.hopper.loadKg(), metre_kg / 2., 0.1);
    digging.move(UP, 0., 0., 0.45, 5.);
    EXPECT_NEAR(digging.hopper.loadKg(), 0., 1e-6);
}

TEST(HopperLoad, CountsAHoleOnce)
{
    Digging digging{UP};
    digging.move(DOWN, 0., 4., 0., 5.);
    const double hole_kg = digging.hopper.loadKg();
    EXPECT_GT(hole_kg, 0.5);

    for (int i = 0; i < 5; i++)
    {
        digging.move(UP, 0., 4., 0., 5.);
        digging.move(DOWN, 0., 4., 0., 5.);
    }

    EXPECT_NEAR(digging.hopper.loadKg(), hole_kg, 1e-6);
}

TEST(HopperLoad, EndsWhereTheHopperIsFull)
{
    Digging digging{DOWN};
    digging.move(DOWN, 10., 200., 0., 300.);
    EXPECT_DOUBLE_EQ(digging.hopper.loadKg(), 45. * 1.2);
}

TEST(HopperLoad, KeepsItsCountWhenAMotorCountsAnew)
{
    Digging digging{DOWN};
    digging.move(DOWN, 1., 20., 0., 30.);
    const double before_kg = digging.hopper.loadKg();

    digging.states.motors[HOPPER_BELT].position_turns += 500.;
    digging.states.motors[TRACK_LEFT].position_turns = 0.;
    digging.move(DOWN, 0., 0., 0., 0.05);
    EXPECT_DOUBLE_EQ(digging.hopper.loadKg(), before_kg);
}

}  // namespace lance::control
