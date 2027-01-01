// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include <gtest/gtest.h>

#include "lidar/bench_scan.hpp"
#include "lidar/scan.hpp"


namespace lance::lidar
{

// If the mount or the beam table were wrong, the floor wouldn't be flat.
TEST(Scan, TheFloorOfTheBenchLiesAtZero)
{
    const Pose2 pose{1.5, 2.5, 0.7};
    const Scan scan = makeBenchScan(LANCE2, ALL_ARENAS[0], pose, 0);
    const Eigen::Isometry3f mount = LANCE2.lidar_mount().cast<float>();

    size_t num_floor = 0;

    for (size_t beam = 0; beam < NUM_BEAMS; beam++)
    {
        if (scan.isSolid(beam))
        {
            const float z_m = (mount * pointOf(scan, beam)).z();
            EXPECT_GT(z_m, -0.002f);
            num_floor += (z_m < 0.002f);
        }
    }

    EXPECT_GT(num_floor, NUM_BEAMS / 3);
}

TEST(Scan, EveryBeamComesWithinTheTurn)
{
    for (size_t beam = 0; beam < NUM_BEAMS; beam++)
    {
        EXPECT_GE(beamTimeS(beam), 0.);
        EXPECT_LT(beamTimeS(beam), TURN_TIME_S);
    }
}

}  // namespace lance::lidar
