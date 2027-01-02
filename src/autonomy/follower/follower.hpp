// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Drives along a planned path. It looks at where the robot is, never at how far
// the motors turned: on soil a turn is only 0.6 to 0.75 of what the tracks do
// (docs/robots.md).

#pragma once

#include <optional>
#include <span>
#include <vector>

#include "autonomy/planner/planner.hpp"
#include "robot/robot_state.hpp"


namespace lance::autonomy
{

struct FollowerParams
{
    double near_speed_mps{0.2};
    double turn_share{0.7};
    double reaction_s{0.3};

    double line_gain_per_m2{8.};
    double heading_gain_per_m{5.};
    double turn_gain_per_s{1.5};
    double turn_push_radpss{0.3};
    double slowing_per_s{0.6};

    double max_off_line_m{0.2};
    double max_off_heading_rad{0.6};

    void describe(ParamSet& set);
};

enum class Following : uint8_t
{
    OnTheWay,
    Arrived,
    OffThePath
};

class Follower
{
public:
    Follower(
        const RobotModel& robot,
        const Pace& pace,
        const FollowerParams& params);

public:
    void follow(Path path);
    void forgetPath();
    bool hasPath() const { return !this->points.empty(); }

    /* Sets driving and turning in the command, nothing else. */
    Following step(const Pose2& robot_at, double time_s, RobotCommand& command);

    std::span<const PathPoint> pointsAhead() const;
    /* How far the robot is beside the path, to the left of its heading. */
    double offLineM() const { return this->off_line_m; }

protected:
    /* Points that are reached in the same gear as the next one. */
    size_t endOfLeg() const;
    double wayTo(size_t point) const { return this->way_m[point]; }

    /* How much harder it has to turn, as the heading stays as it was. */
    double turnPush(const Pose2& robot_at);

    /* Nothing if this leg is done. */
    std::optional<Following>
        turn(const Pose2& robot_at, size_t last, RobotCommand& command);
    std::optional<Following>
        drive(const Pose2& robot_at, size_t last, RobotCommand& command);

    /* How far along from the point `at` to the next one, 1 is there. */
    double shareOfStep(const Pose2& robot_at) const;
    double bendPerM(double way_m, size_t last) const;
    double speedAt(double way_m, size_t last) const;
    void keepWithinTracks(RobotCommand& command) const;

protected:
    const RobotModel& robot;
    const Pace& pace;
    const FollowerParams& params;

    std::vector<PathPoint> points;
    std::vector<double> way_m;  // from the start to each point
    size_t at{0};               // the last one that the robot has passed
    double off_line_m{0.};

    double now_s{0.};
    double last_turn_s{-1e9};  // of a step that turned on the spot
    // When the robot last turned a little, and its heading then
    double turned_s{0.};
    double turned_heading_rad{0.};
};

}  // namespace lance::autonomy
