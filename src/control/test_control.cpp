// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include <gtest/gtest.h>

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

}  // namespace lance::control
