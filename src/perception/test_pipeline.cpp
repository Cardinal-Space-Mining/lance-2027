// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include <chrono>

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

int numPointsNear(const SparseMap& map, double x_m, double y_m)
{
    int num_points = 0;
    map.forEach(
        [&](const Voxel& voxel)
        {
            const Eigen::Vector2d off{
                voxel.point.x() - x_m,
                voxel.point.y() - y_m};
            num_points += off.norm() < 0.15 && voxel.point.z() > 0.1;
        });
    return num_points;
}

// Who walks by leaves the map again, and the ground behind them stays in it.
TEST(SparseMap, ForgetsWhoLeft)
{
    SparseMap map{LANCE2, {}};
    Odometry odometry{LANCE2, {}};
    ASSERT_TRUE(odometry.addScan(
        lidar::makeBenchScan(LANCE2, ALL_ARENAS[0], {1.5, 2.1, 0.}, 1)));
    const Points& empty_arena = odometry.scanPoints();
    const Eigen::Vector3f lidar =
        LANCE2.lidar_mount().translation().cast<float>();

    // All beams 10 degrees to the left and right of 45 end 1.2 m away
    Points with_person = empty_arena;
    for (Eigen::Vector3f& point : with_person)
    {
        const Eigen::Vector3f way = point - lidar;
        const float aside_rad = std::atan2(way.y(), way.x()) - 0.785f;
        const float distance_m = way.head<2>().norm();
        if (std::abs(aside_rad) < 0.17f && distance_m > 1.2f)
        {
            point = lidar + way * (1.2f / distance_m);
        }
    }

    const double person_x_m = lidar.x() + 1.2 * std::cos(0.785);
    const double person_y_m = lidar.y() + 1.2 * std::sin(0.785);
    const auto look = [&](const Points& points)
    {
        for (int i = 0; i < 20; i++)
        {
            map.addScan(Eigen::Isometry3d::Identity(), points);
        }
    };

    look(empty_arena);
    const size_t num_before = map.numPoints();
    look(with_person);
    EXPECT_GT(numPointsNear(map, person_x_m, person_y_m), 20);
    look(empty_arena);
    EXPECT_EQ(numPointsNear(map, person_x_m, person_y_m), 0);
    EXPECT_GE(map.numPoints(), num_before * 99 / 100);
}

/* Ground around the robot up to so far away, beyond what it sees. */
class WideMap : public SparseMap
{
public:
    explicit WideMap(float reach_m) : SparseMap{LANCE2, {.kept_range_m = 100.}}
    {
        constexpr float APART_M = 0.16f;  // a block for each

        for (float x_m = -reach_m; x_m < reach_m; x_m += APART_M)
        {
            for (float y_m = -reach_m; y_m < reach_m; y_m += APART_M)
            {
                if (std::max(std::abs(x_m), std::abs(y_m)) > 6.f)
                {
                    this->voxels.add({x_m, y_m, 0.f});
                }
            }
        }
    }
};

// It did twice by accident: once in 2026, and again when it was ported.
TEST(SparseMap, TakesNoLongerWhenItIsLarge)
{
    Odometry odometry{LANCE2, {}};
    ASSERT_TRUE(odometry.addScan(
        lidar::makeBenchScan(LANCE2, ALL_ARENAS[0], {1.5, 2.1, 0.}, 1)));

    const auto fastestScanMs = [&](SparseMap map)
    {
        double fastest_ms = 1e9;

        for (int i = 0; i < 20; i++)
        {
            const auto began = std::chrono::steady_clock::now();
            map.addScan(Eigen::Isometry3d::Identity(), odometry.scanPoints());
            const std::chrono::duration<double, std::milli> took =
                std::chrono::steady_clock::now() - began;
            fastest_ms = std::min(fastest_ms, took.count());
        }

        return fastest_ms;
    };

    EXPECT_LT(fastestScanMs(WideMap{30.f}), 1.5 * fastestScanMs(WideMap{6.f}));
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

// Guidebook 16.3.2: the arena's walls stand where the boards do, and may not help.
TEST(Alignment, FindsTheArenaByTheBoardsAndNotByTheWalls)
{
    const Pose2 pose{1.1, 1., -2.5};
    Pipeline by_boards{LANCE2, {}};
    Pipeline by_walls{LANCE2, {}};

    for (int i = 1; i <= 15; i++)
    {
        lidar::Scan scan =
            lidar::makeBenchScan(LANCE2, ALL_ARENAS[0], pose, i * 50'000'000);
        by_boards.addScan(scan);
        scan.flags.fill(0);
        by_walls.addScan(scan);
    }

    const PoseEstimate& found = by_boards.pose();
    ASSERT_TRUE(found.is_aligned);
    const Pose2 place = toPose2(found.map_from_odom * found.odom_from_base);
    EXPECT_NEAR(place.x_m, pose.x_m, 0.01);
    EXPECT_NEAR(place.y_m, pose.y_m, 0.01);
    EXPECT_NEAR(place.heading_rad, pose.heading_rad, 0.005);

    EXPECT_FALSE(by_walls.pose().is_aligned);
    by_boards.resetOdometry();
    EXPECT_FALSE(by_boards.pose().is_aligned);
}

/* Two boards that lean back, with their corner at x_m, -1. */
Points boardsAt(float x_m)
{
    constexpr float LEAN = 0.05f;
    const Eigen::Vector3f corner{x_m, -1.f, 0.f};
    Points points;

    for (float along_m = 0.1f; along_m < 0.7f; along_m += 0.03f)
    {
        for (float up_m = 0.1f; up_m < 0.7f; up_m += 0.03f)
        {
            const float back_m = -LEAN * up_m;
            points.push_back(corner + Eigen::Vector3f{back_m, along_m, up_m});
            points.push_back(corner + Eigen::Vector3f{along_m, back_m, up_m});
        }
    }

    return points;
}

// People set the boards up while the robot is switched on already. Later in the
// match they show the corner worse than the odometry remembers it.
TEST(Alignment, FollowsTheBoardsUntilTheRobotDrivesOff)
{
    Alignment alignment{{}};
    const auto cornerAfterLooking = [&](float boards_x_m, double robot_x_m)
    {
        const Eigen::Isometry3d robot{
            Eigen::Translation3d{robot_x_m, 0., 0.}
        };
        const Points seen =
            boardsAt(boards_x_m - static_cast<float>(robot_x_m));

        for (int i = 0; i < 80; i++)
        {
            alignment.addScan(seen, robot);
        }

        return alignment.mapFromOdom()->inverse().translation().x();
    };

    EXPECT_NEAR(cornerAfterLooking(-1.f, 0.), -1., 0.01);
    EXPECT_NEAR(cornerAfterLooking(-0.8f, 0.), -0.8, 0.01);
    EXPECT_NEAR(cornerAfterLooking(-0.8f, 2.), -0.8, 0.01);
    EXPECT_NEAR(cornerAfterLooking(-0.5f, 0.), -0.8, 0.01);
}

}  // namespace lance::perception
