// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "autonomy/follower/stuck.hpp"

#include <cmath>


namespace lance::autonomy
{

void StuckWatch::update(
    const Pose2& robot_at,
    double time_s,
    const RobotCommand& told)
{
    // More than the odometry trembles, and less than the slowest driving does
    constexpr double A_LITTLE_M = 0.04;
    constexpr double A_LITTLE_RAD = 0.06;
    constexpr double PATIENCE_S = 4.;

    const bool should_move =
        told.drive_speed_mps != 0. || told.turn_rate_radps != 0.;
    const double moved_m = std::hypot(
        robot_at.x_m - this->was_at.x_m,
        robot_at.y_m - this->was_at.y_m);
    const double turned_rad =
        std::abs(wrapAngle(robot_at.heading_rad - this->was_at.heading_rad));

    if (!this->has_begun || !should_move || moved_m > A_LITTLE_M ||
        turned_rad > A_LITTLE_RAD)
    {
        this->has_begun = true;
        this->was_at = robot_at;
        this->moved_s = time_s;
    }

    this->is_stuck = time_s - this->moved_s > PATIENCE_S;
}

}  // namespace lance::autonomy
