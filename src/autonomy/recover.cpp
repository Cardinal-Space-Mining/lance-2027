// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "autonomy/recover.hpp"

#include <algorithm>
#include <cmath>

#include "autonomy/planner/ground.hpp"


namespace lance::autonomy
{

void RecoverParams::describe(ParamSet& set)
{
    set.add(
        "speed_mps",
        this->speed_mps,
        0.05,
        0.45,
        "How fast it drives out of a hole");
    set.add(
        "distance_m",
        this->distance_m,
        0.1,
        1.5,
        "How far, before it plans anew");
}

Step Recover::step(const Situation& now)
{
    Step step;
    step.command.hopper_mode = HopperMode::Angle;
    step.command.hopper_value = 0.;  // level: the scoops are off the ground

    if (!now.pose.is_tracking)
    {
        step.stage = "standing";
        step.reason = "the odometry is lost";
        return step;
    }

    const Pose2 robot_at = toPose2(now.pose.odom_from_base);

    if (this->attempt == Try::None || this->watch.isStuck())
    {
        this->tryNext(now, robot_at);
    }
    if (this->attempt == Try::GiveUp)
    {
        step.progress = Progress::Failed;
        step.reason = "it gets neither back nor ahead";
        return step;
    }

    const double moved_m = std::hypot(
        robot_at.x_m - this->from.x_m,
        robot_at.y_m - this->from.y_m);

    if (moved_m > this->way_m)
    {
        step.progress = Progress::Done;
        step.reason = "moved, so it isn't stuck there any more";
        return step;
    }

    const bool is_back = this->attempt == Try::Back;
    step.stage = is_back ? "backing out" : "driving out ahead";
    step.reason =
        is_back ? "the way that it came" : "backwards there is no way";
    step.command.drive_speed_mps =
        is_back ? -this->params.speed_mps : this->params.speed_mps;

    this->watch.update(robot_at, now.time_s, step.command);
    return step;
}

void Recover::tryNext(const Situation& now, const Pose2& robot_at)
{
    constexpr double WORTH_IT_M = 0.15;

    do
    {
        this->attempt = this->attempt == Try::None   ? Try::Back
                        : this->attempt == Try::Back ? Try::Ahead
                                                     : Try::GiveUp;
        this->way_m = this->roomFor(this->attempt, now, robot_at);
    } while (this->attempt != Try::GiveUp && this->way_m < WORTH_IT_M);

    this->from = robot_at;
    this->watch.forget();
}

double Recover::roomFor(
    Try attempt,
    const Situation& now,
    const Pose2& robot_at) const
{
    constexpr double STEP_M = 0.05;

    if (!now.terrain)
    {
        return 0.;
    }

    const Ground ground{*now.terrain, this->robot, robot_at, 0., 0., true};
    const double direction = attempt == Try::Back ? -1. : 1.;
    double room_m = 0.;

    while (room_m < this->params.distance_m &&
           ground.isFree(
               this->robot,
               compose(robot_at, {direction * (room_m + STEP_M), 0., 0.})))
    {
        room_m += STEP_M;
    }

    return std::min(room_m, this->params.distance_m);
}

}  // namespace lance::autonomy
