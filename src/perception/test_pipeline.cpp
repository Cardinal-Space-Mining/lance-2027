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

TEST(Pipeline, DeadReckoningFollowsTheTracks)
{
    PerceptionParams params;
    Pipeline pipeline{LANCE2, params};
    MotorStates states;
    const double rps = 0.2 / LANCE2.tracks.metresPerMotorTurn();

    for (int i = 0; i <= 20; i++)
    {
        states.stamp_ns = 1'000'000'000 + i * 50'000'000LL;
        states.motors[TRACK_LEFT].velocity_rps = rps;
        states.motors[TRACK_RIGHT].velocity_rps = rps;
        pipeline.addMotors(states);
    }

    pipeline.addScan({});
    EXPECT_NEAR(pipeline.pose().odom_from_base.translation().x(), 0.2, 1e-6);
}

}  // namespace lance::perception
