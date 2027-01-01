// Cardinal Space Mining Club, LANCE 2027. MIT license.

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
