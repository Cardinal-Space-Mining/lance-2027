// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "autonomy/follower/navigator.hpp"

#include <cmath>
#include <format>

#include "common/log.hpp"


namespace lance::autonomy
{

namespace
{

/* Through the whole of it, as the map's ground isn't quite level in odom. */
Pose2 inOdom(const perception::PoseEstimate& pose, const Pose2& on_map)
{
    const Eigen::Isometry3d odom_from_map = pose.map_from_odom.inverse();
    const Eigen::Vector3d place =
        odom_from_map * Eigen::Vector3d{on_map.x_m, on_map.y_m, 0.};
    const Eigen::Vector3d ahead =
        odom_from_map.linear() * Eigen::Vector3d{
                                     std::cos(on_map.heading_rad),
                                     std::sin(on_map.heading_rad),
                                     0.};

    return {place.x(), place.y(), std::atan2(ahead.y(), ahead.x())};
}

}  // namespace


void DriveParams::describe(ParamSet& set)
{
    set.addGroup("pace", this->pace);
    set.addGroup("planner", this->planner);
    set.addGroup("follower", this->follower);
    set.add(
        "max_pose_age_s",
        this->max_pose_age_s,
        0.1,
        5.,
        "Stands still if the newest pose is older");
    set.add(
        "max_terrain_age_s",
        this->max_terrain_age_s,
        0.5,
        30.,
        "Stands still if no terrain grid came for this long");
}

Navigator::Navigator(const RobotModel& robot, const DriveParams& params) :
    robot{robot},
    params{params},
    planner{robot, params.pace, params.planner},
    follower{robot, params.pace, params.follower}
{
}

void Navigator::goTo(const Pose2& goal_on_map)
{
    this->goal_on_map = goal_on_map;
    this->follower.forgetPath();
    this->stuck.forget();
}

Step Navigator::step(const Situation& now)
{
    this->hearTerrain(now);

    Step step{.stage = "driving"};
    step.command.hopper_mode = HopperMode::Angle;
    step.command.hopper_value = 0.;  // level: the scoops are 18 cm up

    const std::string wait = this->reasonToWait(now);
    if (!wait.empty())
    {
        this->stand(step, wait);
        return step;
    }

    const Pose2 goal = inOdom(now.pose, this->goal_on_map);
    const std::string why = this->reasonToPlan(now, goal);
    if (!why.empty())
    {
        this->follower.forgetPath();
        step.stage = "planning";

        if (!this->is_standing)
        {
            this->stand(step, why);
            return step;
        }
        if (!this->plan(now, goal, step))
        {
            return step;
        }
    }

    const Pose2 robot_at = toPose2(now.pose.odom_from_base);

    switch (this->follower.step(robot_at, now.time_s, step.command))
    {
        case Following::OnTheWay:
            this->is_standing = false;
            step.reason = this->decision;
            break;
        case Following::OffThePath:
            this->follower.forgetPath();
            this->stand(step, "it got off the path");
            break;
        case Following::Arrived:
            this->stand(step, "");
            step.progress = Progress::Done;
            break;
    }

    this->stuck.update(robot_at, now.time_s, step.command);
    if (this->stuck.isStuck())
    {
        this->stand(step, "it is told to move and doesn't");
        step.progress = Progress::Failed;
    }

    step.path = this->shownPath();
    return step;
}

void Navigator::hearTerrain(const Situation& now)
{
    if (now.terrain != this->terrain)
    {
        this->terrain = now.terrain;
        this->terrain_heard_s = now.time_s;
        this->is_terrain_new = true;
    }
}

std::string Navigator::reasonToWait(const Situation& now) const
{
    constexpr double DIGGER_UP_M = 0.05;

    const double pose_age_s =
        now.time_s - static_cast<double>(now.pose.stamp_ns) * 1e-9;
    const double scoops_up_m = -this->robot.hopper_lift.digDepthM(
        hopperAngle(this->robot, now.motors));

    if (!now.pose.is_tracking)
    {
        return "the odometry has lost its place";
    }
    if (pose_age_s > this->params.max_pose_age_s)
    {
        return std::format("the pose is {:.1f} s old", pose_age_s);
    }
    if (!this->terrain ||
        now.time_s - this->terrain_heard_s > this->params.max_terrain_age_s)
    {
        return "no news of the terrain";
    }
    if (scoops_up_m < DIGGER_UP_M)
    {
        return "lifting the digger off the ground";
    }

    return "";
}

std::string Navigator::reasonToPlan(const Situation& now, const Pose2& goal)
{
    constexpr double MAX_SHIFT_M = 0.03;
    constexpr double MAX_TURN_RAD = 0.03;

    if (!this->follower.hasPath())
    {
        return "no path yet";
    }
    if (now.pose.num_resets != this->planned_resets)
    {
        return "the odometry started over";
    }
    if (std::hypot(
            goal.x_m - this->planned_goal.x_m,
            goal.y_m - this->planned_goal.y_m) > MAX_SHIFT_M ||
        std::abs(wrapAngle(goal.heading_rad - this->planned_goal.heading_rad)) >
            MAX_TURN_RAD)
    {
        return "the map was moved, and the goal with it";
    }
    if (this->is_terrain_new)
    {
        this->is_terrain_new = false;

        if (!this->planner.isFree(
                *this->terrain,
                toPose2(now.pose.odom_from_base),
                this->follower.pointsAhead(),
                this->is_crossing_crater))
        {
            return "something is in the way";
        }
    }

    return "";
}

bool Navigator::plan(const Situation& now, const Pose2& goal, Step& step)
{
    if (!now.pose.is_aligned)
    {
        this->stand(step, "nobody knows yet where in the arena it is");
        step.progress = Progress::Failed;
        return false;
    }

    Path path = this->planner.plan(
        *this->terrain,
        toPose2(now.pose.odom_from_base),
        goal);

    if (path.points.empty())
    {
        this->stand(step, path.problem);
        step.progress = Progress::Failed;
        return false;
    }

    this->is_crossing_crater = path.crosses_crater;
    this->decision = std::format(
        "found a way of {:.0f} s{}",
        path.time_s,
        path.crosses_crater ? ", only through a crater" : "");
    LOG_INFO("autonomy", "{}", this->decision);

    this->planned_goal = goal;
    this->planned_resets = now.pose.num_resets;
    this->is_terrain_new = false;
    this->follower.follow(std::move(path));
    return true;
}

void Navigator::stand(Step& step, const std::string& reason)
{
    step.command.drive_speed_mps = 0.;
    step.command.turn_rate_radps = 0.;
    step.reason = reason;
    this->is_standing = true;
}

/* A point every 10 cm or so, and the last. */
std::vector<Pose2> Navigator::shownPath() const
{
    constexpr size_t EVERY = 7;

    const auto points = this->follower.pointsAhead();
    std::vector<Pose2> path;

    for (size_t i = 0; i < points.size(); i += EVERY)
    {
        path.push_back(points[i].pose);
    }

    if (!points.empty())
    {
        path.push_back(points.back().pose);
    }

    return path;
}

}  // namespace lance::autonomy
