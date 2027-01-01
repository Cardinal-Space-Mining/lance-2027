// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include <gtest/gtest.h>

#include "station/controls.hpp"
#include "station/score.hpp"


namespace lance::station
{

namespace
{

Pad press(std::initializer_list<Button> buttons)
{
    Pad pad;

    for (const Button button : buttons)
    {
        pad.is_down[static_cast<size_t>(button)] = true;
    }

    return pad;
}

}  // namespace


// The example at the end of guidebook section 17.1.
TEST(Score, MatchesTheGuidebooksExample)
{
    RunTotals run;
    run.berm_l = 77.551;
    run.robot_mass_kg = 66.;
    run.energy_wh = 36.;
    run.num_arena_cameras = 1;
    run.bandwidth_mbps = 0.7;
    run.dust_points = 55.;
    run.num_obstacle_contacts = 1;

    const Points points = computePoints(run);
    EXPECT_NEAR(points.mass, 344.6, 0.1);
    EXPECT_NEAR(points.energy, 215.4, 0.1);
    EXPECT_NEAR(points.bandwidth, 84., 1e-9);
    EXPECT_NEAR(points.total + 75., 724., 0.5);  // they add 75 for autonomy
}

// The two examples of section 16.6.3.
TEST(Score, MatchesTheGuidebooksAutonomyExamples)
{
    RunTotals run;
    run.berm_l = 50.;
    run.dig_cycles = 8;
    run.travel_cycles = 15;
    run.dump_cycles = 8;
    run.autonomous_dig_cycles = 1;
    run.autonomous_travel_cycles = 1;
    run.autonomous_dump_cycles = 1;
    EXPECT_NEAR(computePoints(run).autonomy, 72., 1.5);  // they round up thrice

    run.berm_l = 12.5;
    run.dig_cycles = run.autonomous_dig_cycles = 2;
    run.travel_cycles = run.autonomous_travel_cycles = 3;
    run.dump_cycles = run.autonomous_dump_cycles = 2;
    EXPECT_NEAR(computePoints(run).autonomy, 500., 1e-9);
}

TEST(Controls, TheStopButtonWorksInBothLayers)
{
    for (const Pad& pad :
         {press({Button::B}), press({Button::B, Button::Guide})})
    {
        Controls controls{LANCE2};
        controls.update(pad, 0.05);
        EXPECT_TRUE(controls.intent().stop);
        EXPECT_EQ(controls.intent().mode, RequestedMode::Disabled);
    }
}

TEST(Controls, ChoosingAModeNeverMovesTheRobot)
{
    Controls controls{LANCE2};
    Pad pad = press({Button::Guide, Button::Y});
    pad.left_y = 1.;
    controls.update(pad, 0.05);
    EXPECT_EQ(controls.intent().mode, RequestedMode::Teleop);
    EXPECT_DOUBLE_EQ(controls.intent().command.drive_speed_mps, 0.);
}

TEST(Controls, TheDpadOnlyMovesTheCamera)
{
    Controls controls{LANCE2};
    controls.update(press({Button::Left}), 0.05);
    EXPECT_DOUBLE_EQ(controls.view().orbit, -1.);
    EXPECT_DOUBLE_EQ(controls.intent().command.turn_rate_radps, 0.);
}

}  // namespace lance::station
