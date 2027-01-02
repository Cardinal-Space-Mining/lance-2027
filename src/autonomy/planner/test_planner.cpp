// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include <algorithm>
#include <chrono>
#include <set>

#include <gtest/gtest.h>

#include "autonomy/planner/moves.hpp"
#include "autonomy/planner/planner.hpp"


namespace lance::autonomy
{

namespace
{

using perception::COST_BLOCKED;
using perception::TerrainGrid;

/* 6 x 6 m, with a wall across the middle and a gap in it. */
TerrainGrid wallWithGap(double gap_m)
{
    TerrainGrid grid{
        .origin_m = {-3., -3.}
    };
    grid.resize({120, 120});
    grid.cost.assign(grid.cost.size(), perception::COST_FREE);

    for (double y_m = -2.975; y_m < 3.; y_m += grid.resolution_m)
    {
        for (double x_m = -0.075; x_m < 0.1; x_m += grid.resolution_m)
        {
            if (std::abs(y_m) > gap_m / 2.)
            {
                grid.cost[static_cast<size_t>(grid.cellAt({x_m, y_m}))] =
                    COST_BLOCKED;
            }
        }
    }

    return grid;
}

/* All that a move passes over, seen from where it ends if `is_back`. */
std::set<std::pair<int, int>> cellsOf(
    const Move& move,
    int from_heading,
    const Pose2& within,
    bool is_back)
{
    Pose2 first = within;
    first.heading_rad = MoveTable::headingRad(from_heading);
    Footprint footprint = footprintOf(LANCE2, {first}, 0.05);
    footprint.insert(
        footprint.end(),
        move.footprint.begin(),
        move.footprint.end());
    std::set<std::pair<int, int>> cells;

    for (const Run& run : footprint)
    {
        for (int column = run.begin; column < run.end; column++)
        {
            cells.emplace(
                column - (is_back ? move.columns : 0),
                run.row - (is_back ? move.rows : 0));
        }
    }

    return cells;
}

/* Point by point, without the planner's own geometry. */
bool touchesSomething(const TerrainGrid& grid, const Pose2& pose)
{
    constexpr double STEP_M = 0.02;

    for (const OutlineSection& section : LANCE2.outline)
    {
        for (double x_m = section.rear_x_m; x_m <= section.front_x_m;
             x_m += STEP_M)
        {
            for (double y_m = -section.half_width_m;
                 y_m <= section.half_width_m;
                 y_m += STEP_M)
            {
                const Pose2 point = compose(pose, {x_m, y_m});
                const int64_t cell = grid.cellAt({point.x_m, point.y_m});
                if (cell < 0 ||
                    grid.cost[static_cast<size_t>(cell)] == COST_BLOCKED)
                {
                    return true;
                }
            }
        }
    }

    return false;
}

}  // namespace


// Cardinal-Perception #88: up to a tenth of a path was closer to obstacles than
// half of the robot's width. It is 73 cm wide.
TEST(Planner, GoesOnlyWhereTheWholeOutlineFits)
{
    const Pace pace;
    const PlannerParams params;
    const Planner planner{LANCE2, pace, params};
    const Pose2 from{-1.8, -1., 0.};
    const Pose2 to{1.8, 1., PI / 2.};

    const TerrainGrid wide = wallWithGap(0.9);
    const Path path = planner.plan(wide, from, to);
    ASSERT_FALSE(path.points.empty()) << path.problem;
    const Pose2& end = path.points.back().pose;
    EXPECT_NEAR(
        std::hypot(end.x_m - to.x_m, end.y_m - to.y_m),
        0.,
        Planner::GOAL_TOLERANCE_M);
    EXPECT_NEAR(end.heading_rad, to.heading_rad, 1e-6);

    for (const PathPoint& point : path.points)
    {
        ASSERT_FALSE(touchesSomething(wide, point.pose))
            << point.pose.x_m << " " << point.pose.y_m;
    }

    EXPECT_TRUE(planner.plan(wallWithGap(0.7), from, to).points.empty());
}

// Every move that the robot can make, it can make in reverse, over the same cells.
// The search relies on it where it looks from the goal's side.
TEST(Planner, MovesGoBothWays)
{
    const Pose2 within{0.013, 0.031, 0.};
    const MoveTable moves{LANCE2, within, 0.05};

    for (int heading = 0; heading < MoveTable::NUM_HEADINGS; heading++)
    {
        for (const Move& move : moves.from(heading))
        {
            const auto isReverse = [&](const Move& other)
            {
                return other.to_heading == heading &&
                       other.columns == -move.columns &&
                       other.rows == -move.rows &&
                       cellsOf(other, move.to_heading, within, false) ==
                           cellsOf(move, heading, within, true);
            };
            EXPECT_TRUE(
                std::ranges::any_of(moves.from(move.to_heading), isReverse))
                << heading << " to " << move.to_heading;
        }
    }
}

// 2 January 2027, LunaSIM's arena 12: 5 s on a fast computer, in which nobody
// drives. The robot is too wide for the way in, and there is a lot of ground around.
TEST(Planner, NoticesSoonThatTheGoalIsShutIn)
{
    const Pace pace;
    const PlannerParams params;
    const Planner planner{LANCE2, pace, params};
    TerrainGrid grid{
        .origin_m = {-10., -10.}
    };
    grid.resize({400, 400});
    grid.cost.assign(grid.cost.size(), perception::COST_FREE);

    for (double way_m = -1.; way_m <= 1.; way_m += 0.025)
    {
        const auto block = [&grid](double x_m, double y_m)
        {
            grid.cost[static_cast<size_t>(grid.cellAt({x_m, y_m}))] =
                COST_BLOCKED;
        };
        block(way_m, 1.);
        block(way_m, -1.);
        block(1., way_m);
        if (std::abs(way_m) > 0.35)
        {
            block(-1., way_m);
        }
    }

    const auto began = std::chrono::steady_clock::now();
    const Path path = planner.plan(grid, {-3., 0., 0.}, {0., 0., 0.});
    const std::chrono::duration<double> took =
        std::chrono::steady_clock::now() - began;
    EXPECT_TRUE(path.points.empty());
    EXPECT_LT(took.count(), 2.);  // 9 s before
}

// Sam, 2 January 2027: a crater costs points, but so does standing still.
TEST(Planner, CrossesACraterOnlyIfThereIsNoOtherWay)
{
    const Pace pace;
    const PlannerParams params;
    const Planner planner{LANCE2, pace, params};
    const Pose2 from{-1.8, 0., 0.};
    const Pose2 to{1.8, 0., 0.};

    const auto fillGap = [](TerrainGrid grid, double from_y_m, uint8_t kind)
    {
        for (double y_m = from_y_m; y_m < 0.9; y_m += grid.resolution_m)
        {
            const int64_t cell = grid.cellAt({0.01, y_m});
            grid.cost[static_cast<size_t>(cell)] = COST_BLOCKED;
            grid.kind[static_cast<size_t>(cell)] = kind;
        }

        return grid;
    };
    const auto isCrossed = [&](const TerrainGrid& grid)
    {
        const Path path = planner.plan(grid, from, to);
        EXPECT_TRUE(
            path.points.empty() ||
            planner.isFree(grid, from, path.points, path.crosses_crater));
        return path.crosses_crater;
    };

    const TerrainGrid all_crater =
        fillGap(wallWithGap(1.8), -0.9, perception::KIND_CRATER);
    EXPECT_TRUE(isCrossed(all_crater));

    const TerrainGrid way_beside =
        fillGap(wallWithGap(1.8), 0.2, perception::KIND_CRATER);
    EXPECT_FALSE(isCrossed(way_beside));
    EXPECT_FALSE(planner.plan(way_beside, from, to).points.empty());

    const TerrainGrid rocks =
        fillGap(wallWithGap(1.8), -0.9, perception::KIND_ROCK);
    EXPECT_TRUE(planner.plan(rocks, from, to).points.empty());
}

}  // namespace lance::autonomy
