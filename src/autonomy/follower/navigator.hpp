// Cardinal Space Mining Club, LANCE 2027. MIT license.

// "Go there", for every task that has to get somewhere:
//
//   this->navigator.goTo(place_on_map);
//   return this->navigator.step(now);    // until it is Done or Failed
//
// It plans, drives, and plans anew when the path is no good any more. The robot
// stands while it plans, and whenever it doesn't know where it is.

#pragma once

#include "autonomy/follower/follower.hpp"
#include "autonomy/follower/stuck.hpp"
#include "autonomy/planner/planner.hpp"
#include "autonomy/task.hpp"


namespace lance::autonomy
{

struct DriveParams
{
    Pace pace;
    PlannerParams planner;
    FollowerParams follower;

    double max_pose_age_s{0.5};
    double max_terrain_age_s{2.};

    void describe(ParamSet& set);
};

class Navigator
{
public:
    Navigator(const RobotModel& robot, const DriveParams& params);

public:
    /* In the map's frame. Ends whatever it was doing. */
    void goTo(const Pose2& goal_on_map);

    /* Failed: there is no way, or the robot is stuck, and `reason` says why. Also brings the hopper to
     * where the digger is off the ground. */
    Step step(const Situation& now);

    bool isStuck() const { return this->stuck.isStuck(); }

protected:
    void hearTerrain(const Situation& now);

    /* In words, or nothing. */
    std::string reasonToWait(const Situation& now) const;
    std::string reasonToPlan(const Situation& now, const Pose2& goal);

    bool plan(const Situation& now, const Pose2& goal, Step& step);
    void stand(Step& step, const std::string& reason);
    std::vector<Pose2> shownPath() const;

protected:
    const RobotModel& robot;
    const DriveParams& params;
    Planner planner;
    Follower follower;
    StuckWatch stuck;

    Pose2 goal_on_map;
    bool is_standing{false};  // was told to, in the last step

    std::string decision;  // about the path, in words

    // What the path was planned with
    Pose2 planned_goal;
    uint32_t planned_resets{0};
    bool is_crossing_crater{false};

    std::shared_ptr<const perception::TerrainGrid> terrain;
    double terrain_heard_s{0.};
    bool is_terrain_new{false};
};

}  // namespace lance::autonomy
