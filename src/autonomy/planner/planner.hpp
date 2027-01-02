// Cardinal Space Mining Club, LANCE 2027. MIT license.

// A way from here to there over the terrain grid, in place and heading, that
// the robot's whole outline fits through: forwards, backwards and turning on the
// spot. Or the answer that there is none.

#pragma once

#include <span>
#include <string>
#include <vector>

#include "autonomy/planner/moves.hpp"
#include "common/params.hpp"
#include "perception/terrain/terrain_grid.hpp"


namespace lance::autonomy
{

/* How fast the robot goes, over the ground. */
struct Pace
{
    double speed_mps{0.35};
    double turn_rate_radps{0.5};

    void describe(ParamSet& set);
};

/* Ways are compared by the time they take. Bad ground costs extra time: so much
 * per metre if all of the robot stood on it, less if only a part does. */
struct PlannerParams
{
    double stop_s{1.};
    double back_factor{1.25};

    double room_m{0.05};
    double clearance_m{0.15};
    double near_cost_s_per_m{40.};
    double rough_cost_s_per_m{5.};
    double unknown_cost_s_per_m{10.};
    double unknown_behind_cost_s_per_m{60.};

    void describe(ParamSet& set);
};

struct PathPoint
{
    Pose2 pose;
    Gear gear{Gear::Turn};  // how the robot gets here from the point before
    bool is_near{false};    // to something blocked
};

/* Points are at most 1.5 cm apart, for every corner of the robot. */
struct Path
{
    std::vector<PathPoint> points;  // empty: there is no way
    double time_s{0.};
    bool crosses_crater{false};  // as there is no other way
    std::string problem;         // why there is none, in words
};

class Planner
{
public:
    /* How far from the goal a way may end. Its heading is exact. */
    static constexpr double GOAL_TOLERANCE_M = 0.05;

public:
    Planner(
        const RobotModel& robot,
        const Pace& pace,
        const PlannerParams& params);

public:
    /* All poses in the grid's frame. */
    Path plan(
        const perception::TerrainGrid& grid,
        const Pose2& robot_at,
        const Pose2& goal) const;

    /* Whether the outline still touches nothing blocked on these points. */
    bool isFree(
        const perception::TerrainGrid& grid,
        const Pose2& robot_at,
        std::span<const PathPoint> points,
        bool may_cross_craters) const;

protected:
    const RobotModel& robot;
    const Pace& pace;
    const PlannerParams& params;
};

}  // namespace lance::autonomy
