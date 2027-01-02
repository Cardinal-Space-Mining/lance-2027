// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "autonomy/work/dig.hpp"

#include <algorithm>
#include <cmath>
#include <format>

#include "autonomy/follower/navigator.hpp"


namespace lance::autonomy
{

Step Dig::step(const Situation& now)
{
    Step step;

    if (!now.pose.is_tracking || !now.terrain)
    {
        step.stage = "standing";
        step.reason =
            now.terrain ? "the odometry is lost" : "no terrain grid yet";
        return step;
    }
    if (this->stage == Stage::Begin)
    {
        this->begin(now);
    }
    if (now.is_trencher_stalled &&
        (this->stage == Stage::Lowering || this->stage == Stage::Digging))
    {
        this->num_jams++;
        this->angle_when_jammed_rad = hopperAngle(now.robot, now.motors);
        this->enter(Stage::Freeing, now);
    }

    step.command.trencher_speed_mps = now.robot.maxTrencherSpeedMps();

    switch (this->stage)
    {
        case Stage::Begin:
        case Stage::Lowering:
            this->lower(now, step);
            break;
        case Stage::Digging:
            this->creep(now, step);
            break;
        case Stage::Freeing:
            this->freeChain(now, step);
            break;
        case Stage::Raising:
            this->raise(now, step);
            break;
    }

    return step;
}

void Dig::begin(const Situation& now)
{
    const Pose2 on_map =
        toPose2(now.pose.map_from_odom * now.pose.odom_from_base);
    const Strips strips{
        now,
        this->params,
        this->drive.pace,
        this->drive.planner};

    this->line = toPose2(now.pose.odom_from_base);
    this->length_m = strips.from(on_map).length_m;
    this->enter(Stage::Lowering, now);
}

void Dig::enter(Stage stage, const Situation& now)
{
    this->stage = stage;
    this->stage_began_s = now.time_s;
    this->deepest_m = this->depthOf(now);
    this->deepest_s = now.time_s;
    this->stuck.forget();
}

void Dig::lower(const Situation& now, Step& step)
{
    constexpr double CLOSE_M = 0.005;
    constexpr double PROGRESS_M = 0.003;
    constexpr double PATIENCE_S = 6.;

    const double depth_m = this->depthOf(now);
    step.stage = "lowering the scoops";
    step.reason = std::format("{:.0f} mm deep", depth_m * 1000.);
    step.command.hopper_mode = HopperMode::Angle;
    step.command.hopper_value =
        now.robot.hopper_lift.angleForDepth(this->params.depth_m);

    if (depth_m > this->params.depth_m - CLOSE_M)
    {
        this->enter(Stage::Digging, now);
    }
    else if (depth_m > this->deepest_m + PROGRESS_M)
    {
        this->deepest_m = depth_m;
        this->deepest_s = now.time_s;
    }
    else if (now.time_s - this->deepest_s > PATIENCE_S)
    {
        this->endStrip(now, "the scoops don't go in");
    }
}

void Dig::creep(const Situation& now, Step& step)
{
    constexpr double HEADING_GAIN_PER_S = 1.2;
    constexpr double ASIDE_GAIN = 1.5;  // rad/s for each metre beside the line
    constexpr double MAX_TURN_RADPS = 0.06;

    const Pose2 robot_at = toPose2(now.pose.odom_from_base);
    const double x_m = robot_at.x_m - this->line.x_m;
    const double y_m = robot_at.y_m - this->line.y_m;
    const double c = std::cos(this->line.heading_rad);
    const double s = std::sin(this->line.heading_rad);
    const double along_m = x_m * c + y_m * s;
    const double aside_m = y_m * c - x_m * s;

    step.stage = "digging";
    step.reason = std::format(
        "{:.0f} kg, {:.1f} of {:.1f} m",
        now.hopper_load_kg,
        along_m,
        this->length_m);
    step.command.hopper_mode = HopperMode::Angle;
    step.command.hopper_value =
        now.robot.hopper_lift.angleForDepth(this->params.depth_m);
    step.command.drive_speed_mps = this->params.speed_mps;
    step.command.turn_rate_radps = std::clamp(
        HEADING_GAIN_PER_S *
                wrapAngle(this->line.heading_rad - robot_at.heading_rad) -
            ASIDE_GAIN * aside_m,
        -MAX_TURN_RADPS,
        MAX_TURN_RADPS);

    this->stuck.update(robot_at, now.time_s, step.command);

    if (now.hopper_load_kg >= this->params.wanted_kg)
    {
        this->endStrip(now, "full");
    }
    else if (along_m >= this->length_m)
    {
        this->endStrip(now, "at the end of the strip");
    }
    else if (this->stuck.isStuck())
    {
        this->endStrip(now, "it doesn't get ahead");
    }
}

/* A scoop that wedged comes free only if the chain runs backwards, and every
 * second it is driven against the wedge can pull the chain off (Brandon). */
void Dig::freeChain(const Situation& now, Step& step)
{
    constexpr double BACK_S = 0.5;
    constexpr double LIFT_RAD = 0.03;
    constexpr double PATIENCE_S = 3.;
    constexpr int MAX_JAMS = 2;

    const double since_s = now.time_s - this->stage_began_s;
    const double top_rad = this->angle_when_jammed_rad + LIFT_RAD;
    step.stage = "freeing the chain";
    step.reason = std::format("it jammed, number {}", this->num_jams);
    step.command.trencher_speed_mps =
        since_s < BACK_S ? -now.robot.maxTrencherSpeedMps() : 0.;
    step.command.hopper_mode = HopperMode::Angle;
    step.command.hopper_value = top_rad;

    const bool is_up = hopperAngle(now.robot, now.motors) > top_rad - 0.005;
    if (since_s < BACK_S || (!is_up && since_s < PATIENCE_S))
    {
        return;
    }
    if (this->num_jams >= MAX_JAMS)
    {
        this->is_chain_off = true;
        this->endStrip(now, "the chain keeps jamming");
    }
    else
    {
        this->enter(Stage::Lowering, now);
    }
}

void Dig::raise(const Situation& now, Step& step)
{
    constexpr double CLEAR_M = 0.03;

    // Cleans the scoops on the way up. A chain that jams then has to wait
    this->is_chain_off = this->is_chain_off || now.is_trencher_stalled;

    step.stage = "raising the scoops";
    step.reason = this->why_over;
    step.command.trencher_speed_mps =
        this->is_chain_off ? 0. : now.robot.maxTrencherSpeedMps();
    step.command.hopper_mode = HopperMode::Angle;
    step.command.hopper_value = 0.;

    if (this->depthOf(now) < -CLEAR_M)
    {
        step.progress = Progress::Done;
        step.reason =
            std::format("{}, {:.0f} kg", this->why_over, now.hopper_load_kg);
    }
}

void Dig::endStrip(const Situation& now, const std::string& why)
{
    this->why_over = why;
    this->enter(Stage::Raising, now);
}

double Dig::depthOf(const Situation& now) const
{
    return now.robot.hopper_lift.digDepthM(hopperAngle(now.robot, now.motors));
}

}  // namespace lance::autonomy
