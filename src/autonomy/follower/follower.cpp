// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "autonomy/follower/follower.hpp"

#include <algorithm>
#include <cmath>


namespace lance::autonomy
{

void FollowerParams::describe(ParamSet& set)
{
    set.add(
        "near_speed_mps",
        this->near_speed_mps,
        0.05,
        0.6,
        "Driving close to an obstacle");
    set.add(
        "turn_share",
        this->turn_share,
        0.3,
        1.,
        "How much of a turn of the tracks the robot makes on soil");
    set.add(
        "reaction_s",
        this->reaction_s,
        0.,
        1.,
        "How much earlier a bend is steered: pose, radio and motors are late");
    set.add(
        "line_gain_per_m2",
        this->line_gain_per_m2,
        0.,
        50.,
        "How hard it steers back to the path");
    set.add(
        "heading_gain_per_m",
        this->heading_gain_per_m,
        0.,
        30.,
        "How hard it steers back to the path's heading");
    set.add(
        "turn_gain_per_s",
        this->turn_gain_per_s,
        0.1,
        10.,
        "Turning on the spot: turn rate for what is left to turn");
    set.add(
        "turn_push_radpss",
        this->turn_push_radpss,
        0.,
        2.,
        "How fast a turn on the spot gets harder while the robot doesn't turn");
    set.add(
        "slowing_per_s",
        this->slowing_per_s,
        0.1,
        5.,
        "Towards a stop: speed for what is left of the way");
    set.add(
        "max_off_line_m",
        this->max_off_line_m,
        0.05,
        1.,
        "Farther beside the path than this, a new one is planned");
    set.add(
        "max_off_heading_rad",
        this->max_off_heading_rad,
        0.1,
        1.5,
        "The same for the heading");
}

Follower::Follower(
    const RobotModel& robot,
    const Pace& pace,
    const FollowerParams& params) :
    robot{robot},
    pace{pace},
    params{params}
{
}

void Follower::follow(Path path)
{
    this->forgetPath();
    this->points = std::move(path.points);
    double way_m = 0.;

    for (size_t i = 0; i < this->points.size(); i++)
    {
        const Pose2& pose = this->points[i].pose;
        const Pose2& before = this->points[i == 0 ? 0 : i - 1].pose;
        way_m += std::hypot(pose.x_m - before.x_m, pose.y_m - before.y_m);
        this->way_m.push_back(way_m);
    }
}

void Follower::forgetPath()
{
    this->points.clear();
    this->way_m.clear();
    this->at = 0;
    this->off_line_m = 0.;
}

Following
    Follower::step(const Pose2& robot_at, double time_s, RobotCommand& command)
{
    this->now_s = time_s;

    while (this->at + 1 < this->points.size())
    {
        const size_t last = this->endOfLeg();
        const bool is_turn = this->points[last].gear == Gear::Turn;
        const auto state = is_turn ? this->turn(robot_at, last, command)
                                   : this->drive(robot_at, last, command);
        if (state)
        {
            return *state;
        }

        this->at = last;
    }

    return Following::Arrived;
}

std::span<const PathPoint> Follower::pointsAhead() const
{
    return std::span{this->points}.subspan(
        std::min(this->at, this->points.size()));
}

size_t Follower::endOfLeg() const
{
    size_t last = this->at + 1;

    while (last + 1 < this->points.size() &&
           this->points[last + 1].gear == this->points[last].gear)
    {
        last++;
    }

    return last;
}

/* On soil a slow turn is none at all: the tracks slip. How slow differs from place
 * to place, so it turns harder until something happens. */
double Follower::turnPush(const Pose2& robot_at)
{
    constexpr double A_LITTLE_RAD = 0.02;
    constexpr double PATIENCE_S = 0.5;

    const double turned_rad =
        wrapAngle(robot_at.heading_rad - this->turned_heading_rad);
    const bool has_just_begun = this->now_s - this->last_turn_s > PATIENCE_S;
    this->last_turn_s = this->now_s;

    if (has_just_begun || std::abs(turned_rad) > A_LITTLE_RAD)
    {
        this->turned_s = this->now_s;
        this->turned_heading_rad = robot_at.heading_rad;
    }

    const double waited_s = this->now_s - this->turned_s - PATIENCE_S;
    return std::max(0., waited_s) * this->params.turn_push_radpss;
}

std::optional<Following>
    Follower::turn(const Pose2& robot_at, size_t last, RobotCommand& command)
{
    constexpr double TOLERANCE_RAD = 0.03;
    constexpr double AIM_AHEAD_RAD = 1.;

    const auto leftTo = [&](size_t point)
    {
        return wrapAngle(
            this->points[point].pose.heading_rad - robot_at.heading_rad);
    };

    while (this->at + 1 < last &&
           std::abs(leftTo(this->at + 1)) <= std::abs(leftTo(this->at)))
    {
        this->at++;
    }

    // The shortest way to the last heading may not be the planned one
    size_t aim = this->at;

    while (aim < last && std::abs(leftTo(aim)) < AIM_AHEAD_RAD)
    {
        aim++;
    }

    const double left_rad = leftTo(aim);
    if (aim == last && std::abs(left_rad) < TOLERANCE_RAD)
    {
        return {};
    }

    const double turn_rate_radps = std::copysign(
        std::min(
            std::abs(left_rad) * this->params.turn_gain_per_s +
                this->turnPush(robot_at),
            this->pace.turn_rate_radps),
        left_rad);

    command.drive_speed_mps = 0.;
    command.turn_rate_radps = turn_rate_radps / this->params.turn_share;
    this->keepWithinTracks(command);
    return Following::OnTheWay;
}

std::optional<Following>
    Follower::drive(const Pose2& robot_at, size_t last, RobotCommand& command)
{
    constexpr double TOLERANCE_M = 0.02;

    while (this->at + 1 < last && this->shareOfStep(robot_at) >= 1.)
    {
        this->at++;
    }

    // 1. Where along the path ------
    const double share = std::clamp(this->shareOfStep(robot_at), 0., 1.);
    const Pose2& from = this->points[this->at].pose;
    const Pose2& to = this->points[this->at + 1].pose;
    const double way_m =
        std::lerp(this->wayTo(this->at), this->wayTo(this->at + 1), share);
    if (this->wayTo(last) - way_m < TOLERANCE_M)
    {
        return {};
    }

    // 2. How far off it ------
    const double heading_rad =
        from.heading_rad + share * wrapAngle(to.heading_rad - from.heading_rad);
    const double off_heading_rad =
        wrapAngle(robot_at.heading_rad - heading_rad);
    const double off_x_m = robot_at.x_m - std::lerp(from.x_m, to.x_m, share);
    const double off_y_m = robot_at.y_m - std::lerp(from.y_m, to.y_m, share);
    this->off_line_m =
        std::cos(heading_rad) * off_y_m - std::sin(heading_rad) * off_x_m;

    if (std::abs(this->off_line_m) > this->params.max_off_line_m ||
        std::abs(off_heading_rad) > this->params.max_off_heading_rad)
    {
        return Following::OffThePath;
    }

    // 3. Drive, and turn for each metre as much as the path and the way back to
    // it need ------
    const double speed_mps = this->speedAt(way_m, last);
    const double direction = this->points[last].gear == Gear::Back ? -1. : 1.;
    const double turn_per_m =
        this->bendPerM(way_m + speed_mps * this->params.reaction_s, last) -
        this->params.line_gain_per_m2 * direction * this->off_line_m -
        this->params.heading_gain_per_m * std::sin(off_heading_rad);

    command.drive_speed_mps = direction * speed_mps;
    command.turn_rate_radps = speed_mps * turn_per_m / this->params.turn_share;
    this->keepWithinTracks(command);
    return Following::OnTheWay;
}

double Follower::shareOfStep(const Pose2& robot_at) const
{
    const Pose2& from = this->points[this->at].pose;
    const Pose2& to = this->points[this->at + 1].pose;
    const double x_m = to.x_m - from.x_m;
    const double y_m = to.y_m - from.y_m;

    return ((robot_at.x_m - from.x_m) * x_m + (robot_at.y_m - from.y_m) * y_m) /
           (x_m * x_m + y_m * y_m);
}

double Follower::bendPerM(double way_m, size_t last) const
{
    size_t next = this->at + 1;

    while (next < last && this->wayTo(next) < way_m)
    {
        next++;
    }

    return wrapAngle(
               this->points[next].pose.heading_rad -
               this->points[next - 1].pose.heading_rad) /
           (this->wayTo(next) - this->wayTo(next - 1));
}

/* Slowly beside obstacles and towards the end of a leg. */
double Follower::speedAt(double way_m, size_t last) const
{
    constexpr double LOOK_AHEAD_M = 0.3;
    constexpr double LAST_SPEED_MPS = 0.06;

    double speed_mps = std::min(
        this->pace.speed_mps,
        LAST_SPEED_MPS +
            this->params.slowing_per_s * (this->wayTo(last) - way_m));

    for (size_t i = this->at;
         i <= last && this->wayTo(i) < way_m + LOOK_AHEAD_M;
         i++)
    {
        if (this->points[i].is_near)
        {
            speed_mps = std::min(speed_mps, this->params.near_speed_mps);
        }
    }

    return speed_mps;
}

/* Slower as a whole, so that the bend stays as tight as it was. */
void Follower::keepWithinTracks(RobotCommand& command) const
{
    const TrackSpeeds tracks = toTrackSpeeds(
        this->robot,
        command.drive_speed_mps,
        command.turn_rate_radps);
    const double fastest_mps =
        std::max(std::abs(tracks.left_mps), std::abs(tracks.right_mps));
    const double scale =
        std::min(1., this->robot.maxTrackSpeedMps() / fastest_mps);

    command.drive_speed_mps *= scale;
    command.turn_rate_radps *= scale;
}

}  // namespace lance::autonomy
