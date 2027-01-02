// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include <array>

#include <gtest/gtest.h>

#include "robot/arena.hpp"
#include "robot/robot_model.hpp"


namespace lance
{

// lance-2026 #108: 0.045 m in the code made the robot 20% slower than asked.
// The KSC 2026 logs fit 0.036 m.
TEST(RobotModel, TracksMoveAsFarAsAtKsc)
{
    const double radius_m =
        LANCE2.tracks.metresPerMotorTurn() * LANCE2.tracks.gearing / TWO_PI;
    EXPECT_NEAR(radius_m, 0.036, 0.0005);
}

// The gearing was chosen for this speed.
TEST(RobotModel, Lance3ReachesItsSpeed)
{
    EXPECT_NEAR(LANCE3.maxTrackSpeedMps(), 0.45, 0.005);
}

// The lift's position, and the tape from the floor to the lowest scoop, read in
// May 2026 (csm-dev notebook/2026-12-trencher-depth). The plates of the tracks
// stood at 253.7 mm.
TEST(RobotModel, TheScoopsAreAsDeepAsTheTapeSaid)
{
    const HopperLift& lift = LANCE2.hopper_lift;
    const std::array<std::array<double, 2>, 6> READINGS{
        {{0.960, 476.3},
         {0.709, 393.7},
         {0.316, 254.0},
         {0.200, 219.1},
         {0.076, 177.8},
         {0.002, 152.4}}
    };

    for (const auto& [position, tape_mm] : READINGS)
    {
        const double angle_rad = lift.angleAt(position);
        EXPECT_NEAR(lift.digDepthM(angle_rad) * 1e3, 253.7 - tape_mm, 4.);
        EXPECT_NEAR(lift.positionAt(angle_rad), position, 1e-9);
        EXPECT_NEAR(
            lift.positionAt(angle_rad + 1e-4) - position,
            lift.positionPerRad(position) * 1e-4,
            1e-7);
    }
}

TEST(RobotModel, TurningLeftDrivesTheRightTrack)
{
    const TrackSpeeds speeds = toTrackSpeeds(LANCE2, 0., 1.);
    EXPECT_GT(speeds.right_mps, 0.);
    EXPECT_DOUBLE_EQ(speeds.left_mps, -speeds.right_mps);
}

TEST(RobotModel, UnknownNamesAreRefused)
{
    EXPECT_THROW(findRobot("lance1"), std::invalid_argument);
    EXPECT_THROW(findArena("moon"), std::invalid_argument);
}

}  // namespace lance
