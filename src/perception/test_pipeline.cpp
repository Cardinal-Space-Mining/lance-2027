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

    for (int i = 0; i < 6; i++)
    {
        pipeline.addScan(
            lidar::makeBenchScan(
                LANCE2,
                ALL_ARENAS[0],
                map_from_odom,
                1 + i * 50'000'000));
    }

    // The bench has a stone at x 2.9, y 2.1: 1.4 m ahead
    int num_marked = 0;

    for (double x_m = 1.2; x_m < 1.45; x_m += 0.05)
    {
        const int64_t cell = pipeline.terrain().cellAt({x_m, 0.01});
        ASSERT_GE(cell, 0);
        num_marked += (pipeline.terrain().kind[cell] & KIND_ROCK);
    }

    EXPECT_GT(num_marked, 0);

    // Flat ground beside it. A few scans leave gaps, so look at some cells
    int num_known = 0;

    for (double y_m = 0.4; y_m < 0.6; y_m += 0.05)
    {
        const int64_t beside = pipeline.terrain().cellAt({1.3, y_m});
        if (pipeline.terrain().cost[beside] != COST_UNKNOWN)
        {
            num_known++;
            EXPECT_LT(pipeline.terrain().cost[beside], 60);
        }
    }

    EXPECT_GT(num_known, 0);
}

struct Lump
{
    float x_m;
    float y_m;
    float height_m;  // less than 0: a hollow
};

Eigen::Isometry3d standingAt(double x_m, double y_m, double z_m = 0.)
{
    return Eigen::Isometry3d{
        Eigen::Translation3d{x_m, y_m, z_m}
    };
}

/* Ground in front of the robot with round lumps, 0.5 m across. */
Points groundWith(const std::vector<Lump>& lumps, float slope = 0.f)
{
    Points points;

    for (float x_m = 0.8f; x_m < 3.f; x_m += 0.02f)
    {
        for (float y_m = -1.f; y_m < 1.f; y_m += 0.02f)
        {
            float z_m = slope * x_m;

            for (const Lump& lump : lumps)
            {
                const float away = std::hypot(x_m - lump.x_m, y_m - lump.y_m);
                z_m += lump.height_m * std::max(0.f, 1.f - away / 0.25f);
            }

            points.emplace_back(x_m, y_m, z_m);
        }
    }

    return points;
}

SparseMap makeMap(const std::vector<Lump>& lumps)
{
    SparseMap map{LANCE2, {}};
    map.addScan(Eigen::Isometry3d::Identity(), groundWith(lumps));
    map.addScan(Eigen::Isometry3d::Identity(), groundWith(lumps));
    return map;
}

// Its own heaps and trenches must not shut the robot in, and driving past a rock
// must not wipe it out.
TEST(Terrain, TellsWhatWasThereFromWhatTheRobotDid)
{
    const Lump rock{1.3f, 0.5f, 0.09f};
    const Lump crater{1.3f, -0.5f, -0.12f};
    const Lump heap{2.3f, 0.5f, 0.09f};
    const Lump trench{2.3f, -0.5f, -0.12f};

    Terrain terrain{LANCE2, {}};
    terrain.update(makeMap({rock, crater}), 1);

    for (double y_m = -0.5; y_m <= 0.5; y_m += 0.5)
    {
        terrain.addPose(standingAt(1.3, y_m));
        terrain.addPose(standingAt(2.3, y_m));
    }

    terrain.update(makeMap({rock, crater, heap, trench}), 2);

    const TerrainGrid& grid = terrain.grid();
    const auto at = [&](const Lump& lump)
    { return grid.cellAt({lump.x_m, lump.y_m}); };
    EXPECT_TRUE(grid.kind[at(rock)] & KIND_ROCK);
    EXPECT_TRUE(grid.kind[at(crater)] & KIND_CRATER);
    EXPECT_EQ(grid.cost[at(rock)], COST_BLOCKED);
    EXPECT_EQ(grid.cost[at(crater)], COST_BLOCKED);

    EXPECT_EQ(grid.kind[at(heap)], KIND_OWN | KIND_STEP_UP);
    EXPECT_EQ(grid.kind[at(trench)], KIND_OWN | KIND_STEP_DOWN);
    EXPECT_LT(grid.cost[at(heap)], COST_BLOCKED);
    EXPECT_LT(grid.cost[at(trench)], COST_BLOCKED);

    EXPECT_EQ(grid.cost[grid.cellAt({4., 0.})], COST_UNKNOWN);
}

// Not only in the arena: it may have driven far, up a hill and into a garage.
TEST(Terrain, WorksFarFromTheStartOnAHillUnderACeiling)
{
    constexpr float SLOPE = 0.4f;  // 22 degrees: 1.2 m up at the end
    const Lump rock{1.3f, 0.5f, 0.14f};
    const Eigen::Isometry3d before = standingAt(12., 0., 5.2);
    const Eigen::Isometry3d now = standingAt(14., 0., 6.);

    Points garage = groundWith({rock}, SLOPE);

    for (float x_m = 0.8f; x_m < 3.9f; x_m += 0.02f)
    {
        for (float y_m = -1.f; y_m < 1.f; y_m += 0.02f)
        {
            garage.emplace_back(x_m, y_m, SLOPE * x_m + 2.2f);
        }
    }

    SparseMap map{LANCE2, {.kept_height_m = 5.}};

    for (int i = 0; i < 3; i++)
    {
        map.addScan(now, garage);
    }

    Terrain terrain{LANCE2, {}};
    terrain.addPose(before);
    terrain.update(map, 1);
    terrain.addPose(now);
    terrain.update(map, 2);

    const TerrainGrid& grid = terrain.grid();
    const auto at = [&](double x_m, double y_m)
    { return grid.cellAt({14. + x_m, y_m}); };
    EXPECT_TRUE(grid.kind[at(rock.x_m, rock.y_m)] & KIND_ROCK);
    EXPECT_LT(grid.cost[at(1.3, -0.5)], COST_BLOCKED);
    EXPECT_LT(grid.cost[at(2.5, -0.5)], COST_BLOCKED);
    EXPECT_NEAR(grid.height_mm[at(2.5, -0.5)], 7000, 20);
    EXPECT_EQ(grid.cost[at(3.6, 0.)], COST_UNKNOWN);  // only its ceiling
    EXPECT_TRUE(grid.kind[at(-2., 0.)] & KIND_OWN);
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

/* How long a scan looks for what is near and for what is outside of the limits,
 * with ground so far around the robot. */
double searchTimeUs(float reach_m)
{
    constexpr float APART_M = 0.16f;  // a block for each
    VoxelGrid ground{0.02f};

    for (float x_m = -reach_m; x_m < reach_m; x_m += APART_M)
    {
        for (float y_m = -reach_m; y_m < reach_m; y_m += APART_M)
        {
            ground.add({x_m, y_m, 0.f});
        }
    }

    const Eigen::Vector3f near{4.f, 4.f, 4.f};
    const Eigen::Vector3f limits{100.f, 100.f, 1.f};
    double fastest_us = 1e9;

    for (int i = 0; i < 50; i++)
    {
        const auto began = std::chrono::steady_clock::now();
        EXPECT_GT(ground.blocksIn({-near, near}).size(), 2000);
        EXPECT_EQ(ground.blocksAcross({-limits, limits}).size(), 0);
        const std::chrono::duration<double, std::micro> took =
            std::chrono::steady_clock::now() - began;
        fastest_us = std::min(fastest_us, took.count());
    }

    return fastest_us;
}

// It slowed down in 2026, and again when it was ported: this was 20 times then, and
// is 2 now.
TEST(VoxelGrid, IsSearchedFastWhenItIsLarge)
{
    EXPECT_LT(searchTimeUs(30.f), 6. * searchTimeUs(6.f));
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

// Covered by something, or close to a wall with nothing else in sight: before it
// knew, it claimed to be in places up to 0.8 m off.
TEST(Odometry, RefusesWhatFitsEverywhere)
{
    Odometry odometry{LANCE2, {}};
    const Pose2 pose{1.5, 2.1, 0.};
    ASSERT_TRUE(look(odometry, pose, 1'000'000'000));

    const auto lookThrough = [&](auto&& change)
    {
        static int64_t stamp_ns = 1'000'000'000;
        stamp_ns += 50'000'000;
        lidar::Scan scan =
            lidar::makeBenchScan(LANCE2, ALL_ARENAS[0], pose, stamp_ns);

        for (size_t beam = 0; beam < lidar::NUM_BEAMS; beam++)
        {
            change(scan, beam);
        }

        return odometry.addScan(scan);
    };
    const Eigen::Isometry3f base_from_lidar =
        LANCE2.lidar_mount().cast<float>();

    EXPECT_FALSE(lookThrough(
        [&](lidar::Scan& scan, size_t beam)
        {
            const bool is_floor =
                (base_from_lidar * lidar::pointOf(scan, beam)).z() < 0.02f;
            scan.range_mm[beam] = is_floor ? scan.range_mm[beam] : 0;
        }));
    EXPECT_TRUE(odometry.isBlind());
    EXPECT_FALSE(lookThrough([](lidar::Scan& scan, size_t beam)
                             { scan.range_mm[beam] = 200 + beam % 7; }));
    EXPECT_TRUE(odometry.isBlind());
    EXPECT_TRUE(lookThrough([](lidar::Scan&, size_t) {}));
    EXPECT_FALSE(odometry.isBlind());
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
