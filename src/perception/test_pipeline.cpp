// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include <gtest/gtest.h>

#include "lidar/bench_scan.hpp"
#include "perception/pipeline.hpp"


namespace lance::perception
{

// Scan format, mount, pose and grid have to agree for this to hold.
TEST(Pipeline, MarksAStoneWhereItLies)
{
    const Pose2 map_from_odom{1.5, 2.1, 0.};
    PerceptionParams params;
    Pipeline pipeline{LANCE2, params};
    pipeline.addScan(
        lidar::makeBenchScan(LANCE2, ALL_ARENAS[0], map_from_odom, 1));

    // The bench has a stone at x 2.9, y 2.1: 1.4 m ahead
    int num_marked = 0;

    for (double x_m = 1.2; x_m < 1.45; x_m += 0.05)
    {
        const int64_t cell = pipeline.terrain().cellAt(x_m, 0.01);
        ASSERT_GE(cell, 0);
        num_marked += (pipeline.terrain().kind[cell] & KIND_ROCK);
    }

    EXPECT_GT(num_marked, 0);

    // Flat ground beside it. One scan leaves gaps, so look at a few cells
    int num_known = 0;

    for (double y_m = 0.4; y_m < 0.6; y_m += 0.05)
    {
        const int64_t beside = pipeline.terrain().cellAt(1.3, y_m);
        if (pipeline.terrain().cost[beside] != COST_UNKNOWN)
        {
            num_known++;
            EXPECT_LT(pipeline.terrain().cost[beside], 60);
        }
    }

    EXPECT_GT(num_known, 0);
}

// The robot stands still while the bench looks around, so the IMU does too.
bool look(Odometry& odometry, const Pose2& pose, int64_t stamp_ns)
{
    const Eigen::Quaterniond orientation{
        Eigen::AngleAxisd{pose.heading_rad, Eigen::Vector3d::UnitZ()}
        *
        LANCE2.lidar_mount().linear()
    };
    odometry.addImu({.stamp_ns = stamp_ns, .orientation = orientation});
    odometry.addImu(
        {.stamp_ns = stamp_ns + 49'000'000, .orientation = orientation});
    return odometry.addScan(
        lidar::makeBenchScan(LANCE2, ALL_ARENAS[0], pose, stamp_ns));
}

void expectAt(const Odometry& odometry, const Pose2& began, const Pose2& pose)
{
    // At 0.4 m/s the middle of a real scan is seen 1 cm further on
    const Pose2 found = compose(began, toPose2(odometry.odomFromBase()));
    EXPECT_NEAR(found.x_m, pose.x_m, 0.02);
    EXPECT_NEAR(found.y_m, pose.y_m, 0.02);
    EXPECT_NEAR(found.heading_rad, pose.heading_rad, 0.005);
}

TEST(Odometry, FollowsTheRobotAndFindsItAfterAGap)
{
    Odometry odometry{LANCE2, {}};
    const Pose2 began{1.5, 2.1, 0.};
    Pose2 pose = began;
    int64_t stamp_ns = 1'000'000'000;

    for (int i = 0; i < 20; i++)
    {
        ASSERT_TRUE(look(odometry, pose, stamp_ns));
        expectAt(odometry, began, pose);
        pose = compose(pose, {0.02, 0., 0.03});
        stamp_ns += 50'000'000;
    }

    pose = compose(pose, {0.8, 0., 1.});
    stamp_ns += 5'000'000'000;
    ASSERT_TRUE(look(odometry, pose, stamp_ns));
    expectAt(odometry, began, pose);
}

// A lost telegram left a third of a turn now and then at KSC. Using those threw
// the odometry off by metres.
TEST(Odometry, RefusesAThirdOfATurn)
{
    Odometry odometry{LANCE2, {}};
    lidar::Scan scan =
        lidar::makeBenchScan(LANCE2, ALL_ARENAS[0], {1.5, 2.1, 0.}, 1);

    for (size_t beam = 0; beam < lidar::NUM_BEAMS; beam++)
    {
        if (beam % lidar::NUM_COLUMNS < lidar::NUM_COLUMNS * 2 / 3)
        {
            scan.range_mm[beam] = 0;
        }
    }

    EXPECT_FALSE(odometry.addScan(scan));
}

}  // namespace lance::perception
