// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "autonomy/localize.hpp"

#include <algorithm>
#include <cmath>
#include <format>


namespace lance::autonomy
{

void LocalizeParams::describe(ParamSet& set)
{
    set.add(
        "look_rate_radps",
        this->look_rate_radps,
        0.1,
        1.4,
        "How fast it turns while it sees no boards");
    set.add(
        "turn_rate_radps",
        this->turn_rate_radps,
        0.1,
        1.,
        "How fast it turns towards them, at most");
    set.add(
        "speed_mps",
        this->speed_mps,
        0.03,
        0.3,
        "How fast it goes to them or backs off");
    set.add(
        "distance_m",
        this->distance_m,
        0.7,
        1.6,
        "From the robot to the middle of the boards, for measuring them");
}

Step Localize::step(const Situation& now)
{
    Step step;
    step.command.hopper_mode = HopperMode::Angle;
    step.command.hopper_value = 0.;  // level: the scoops are off the ground

    if (now.pose.is_aligned)
    {
        step.progress = Progress::Done;
        step.reason = "found the boards";
        return step;
    }
    if (!now.pose.is_tracking)
    {
        step.stage = "standing";
        step.reason = "the odometry is lost";
        return step;
    }

    this->follow(now);

    constexpr double PATIENCE_S = 0.5;
    const bool has_boards = this->boards_seen_s >= 0. &&
                            now.time_s - this->boards_seen_s < PATIENCE_S;
    if (has_boards)
    {
        this->goToBoards(now, step);
    }
    else
    {
        this->lookAround(now, step);
    }

    return step;
}

/* How far it has turned, and where the boards are. */
void Localize::follow(const Situation& now)
{
    const double heading_rad = toPose2(now.pose.odom_from_base).heading_rad;

    if (this->has_begun)
    {
        this->turned_rad += wrapAngle(heading_rad - this->heading_rad);
    }

    this->has_begun = true;
    this->heading_rad = heading_rad;

    if (now.pose.reflectors)
    {
        this->boards = *now.pose.reflectors;
        this->boards_seen_s = now.time_s;
        this->turned_when_seen_rad = this->turned_rad;
    }
}

void Localize::lookAround(const Situation&, Step& step)
{
    // More than once around: it may have begun just beside them
    constexpr double ENOUGH_RAD = 1.15 * TWO_PI;

    const double in_vain_rad =
        std::abs(this->turned_rad - this->turned_when_seen_rad);
    this->arrived_s = -1.;

    step.stage = "looking around";
    step.reason = std::format(
        "no boards in sight, turned by {:.0f} degrees",
        in_vain_rad * 180. / PI);

    if (in_vain_rad > ENOUGH_RAD)
    {
        step.progress = Progress::Failed;
        step.reason = "no boards all around";
        return;
    }

    step.command.turn_rate_radps = this->params.look_rate_radps;
}

void Localize::goToBoards(const Situation& now, Step& step)
{
    constexpr double WELL_AIMED_RAD = 0.1;
    constexpr double AIMED_RAD = 0.35;
    constexpr double NEAR_ENOUGH_M = 0.06;
    constexpr double TURN_GAIN_PER_S = 1.;
    constexpr double PATIENCE_S = 6.;

    const double aside_rad = std::atan2(this->boards.y(), this->boards.x());
    const double too_far_m = this->boards.norm() - this->params.distance_m;
    const bool is_aimed = std::abs(aside_rad) < AIMED_RAD;
    const bool is_near = std::abs(too_far_m) < NEAR_ENOUGH_M;

    step.stage = "going to the boards";
    step.reason = std::format(
        "{:.1f} m away, {:.0f} degrees aside",
        this->boards.norm(),
        aside_rad * 180. / PI);

    if (std::abs(aside_rad) > WELL_AIMED_RAD)
    {
        step.command.turn_rate_radps = std::clamp(
            aside_rad * TURN_GAIN_PER_S,
            -this->params.turn_rate_radps,
            this->params.turn_rate_radps);
    }
    if (is_aimed && !is_near)
    {
        step.command.drive_speed_mps =
            std::copysign(this->params.speed_mps, too_far_m);
    }

    const bool has_arrived = std::abs(aside_rad) <= WELL_AIMED_RAD && is_near;
    if (!has_arrived)
    {
        this->arrived_s = -1.;
        return;
    }

    this->arrived_s = this->arrived_s < 0. ? now.time_s : this->arrived_s;
    step.stage = "measuring the boards";

    if (now.time_s - this->arrived_s > PATIENCE_S)
    {
        step.progress = Progress::Failed;
        step.reason = "they reflect, but don't look like our two boards";
    }
}

}  // namespace lance::autonomy
