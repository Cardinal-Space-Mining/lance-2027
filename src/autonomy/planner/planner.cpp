// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "autonomy/planner/planner.hpp"

#include <algorithm>

#include "autonomy/planner/ground.hpp"
#include "autonomy/planner/search.hpp"
#include "common/profile.hpp"


namespace lance::autonomy
{

using perception::TerrainGrid;

void Pace::describe(ParamSet& set)
{
    set.add(
        "speed_mps",
        this->speed_mps,
        0.05,
        0.6,
        "Driving along a path, away from obstacles");
    set.add(
        "turn_rate_radps",
        this->turn_rate_radps,
        0.1,
        1.5,
        "Turning on the spot, as the ground sees it");
}

void PlannerParams::describe(ParamSet& set)
{
    set.add(
        "stop_s",
        this->stop_s,
        0.,
        10.,
        "What a change between forwards, backwards and turning takes");
    set.add(
        "back_factor",
        this->back_factor,
        1.,
        5.,
        "Driving backwards counts as this much longer");
    set.add(
        "room_m",
        this->room_m,
        0.,
        0.3,
        "Kept between outline and obstacles, if there is a way with it");
    set.add(
        "clearance_m",
        this->clearance_m,
        0.,
        0.5,
        "Closer to an obstacle than this costs extra, and is driven slowly");

#define ADD_COST(name, what)                                                   \
    set.add(#name, this->name, 0., 500., "Extra time on ground that is " what)
    ADD_COST(near_cost_s_per_m, "close to an obstacle");
    ADD_COST(rough_cost_s_per_m, "nearly an obstacle itself");
    ADD_COST(unknown_cost_s_per_m, "unknown, going forwards");
    ADD_COST(
        unknown_behind_cost_s_per_m,
        "unknown, going backwards: the LiDAR faces forwards");
#undef ADD_COST
}

Planner::Planner(
    const RobotModel& robot,
    const Pace& pace,
    const PlannerParams& params) :
    robot{robot},
    pace{pace},
    params{params}
{
}

Path Planner::plan(
    const TerrainGrid& grid,
    const Pose2& robot_at,
    const Pose2& goal) const
{
    PROFILE_SCOPE("autonomy/plan");

    const auto groundWith = [&](double room_m, bool may_cross_craters)
    {
        return Ground{
            grid,
            this->robot,
            robot_at,
            room_m,
            this->params.clearance_m,
            may_cross_craters};
    };
    const Ground roomy = groundWith(this->params.room_m, false);
    const MoveTable moves{
        this->robot,
        roomy.withinCell(robot_at),
        grid.resolution_m};

    const auto searchOn = [&](const Ground& ground)
    {
        Search search{
            this->robot,
            this->pace,
            this->params,
            ground,
            moves,
            robot_at,
            goal};
        return search.run();
    };

    Path path = searchOn(roomy);
    if (path.points.empty())
    {
        // Something may be closer already than the robot would like
        path = searchOn(groundWith(0., false));
    }
    if (path.points.empty())
    {
        // A crater costs points, but so does standing still
        path = searchOn(groundWith(0., true));
        path.crosses_crater = !path.points.empty();
    }

    return path;
}

bool Planner::isFree(
    const TerrainGrid& grid,
    const Pose2& robot_at,
    std::span<const PathPoint> points,
    bool may_cross_craters) const
{
    const Ground ground{grid, this->robot, robot_at, 0., 0., may_cross_craters};

    return std::all_of(
        points.begin(),
        points.end(),
        [&](const PathPoint& point)
        { return ground.isFree(this->robot, point.pose); });
}

}  // namespace lance::autonomy
