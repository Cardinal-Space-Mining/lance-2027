// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "control/motor_mapping.hpp"

#include <algorithm>
#include <cmath>


namespace lance::control
{

void MappingParams::describe(ParamSet& set)
{
    set.add(
        "max_acceleration_mpss",
        this->max_acceleration_mpss,
        0.1,
        5.,
        "How fast a track may change its speed");
    set.add(
        "hopper_gain_per_s",
        this->hopper_gain_per_s,
        0.5,
        20.,
        "How hard the hopper is moved towards a wanted angle");
    set.add(
        "max_hopper_rate_radps",
        this->max_hopper_rate_radps,
        0.01,
        0.3,
        "Fastest the hopper tilts");
}

MotorCommands MotorMapping::map(
    const RobotCommand& command,
    const MotorStates& states,
    double step_s)
{
    // If a track would be too fast, slow both: the robot keeps its curve
    TrackSpeeds wanted = toTrackSpeeds(
        this->robot,
        command.drive_speed_mps,
        command.turn_rate_radps);
    const double fastest_mps =
        std::max(std::abs(wanted.left_mps), std::abs(wanted.right_mps));
    const double scale = fastest_mps > this->robot.maxTrackSpeedMps()
                             ? this->robot.maxTrackSpeedMps() / fastest_mps
                             : 1.;

    this->last.left_mps =
        this->ramp(wanted.left_mps * scale, this->last.left_mps, step_s);
    this->last.right_mps =
        this->ramp(wanted.right_mps * scale, this->last.right_mps, step_s);

    const double trencher_mps = std::clamp(
        command.trencher_speed_mps,
        -this->robot.maxTrencherSpeedMps(),
        this->robot.maxTrencherSpeedMps());
    const double belt_mps = std::clamp(
        command.hopper_belt_speed_mps,
        -this->robot.maxHopperBeltSpeedMps(),
        this->robot.maxHopperBeltSpeedMps());
    const double hopper_travel_rad =
        this->robot.hopper_highest_rad - this->robot.hopper_lowest_rad;

    MotorCommands motors;
    motors[TRACK_LEFT] = {
        MotorMode::Velocity,
        this->last.left_mps / this->robot.tracks.metresPerMotorTurn()};
    motors[TRACK_RIGHT] = {
        MotorMode::Velocity,
        this->last.right_mps / this->robot.tracks.metresPerMotorTurn()};
    motors[TRENCHER] = {
        MotorMode::Velocity,
        trencher_mps / this->robot.trencher.metresPerMotorTurn()};
    motors[HOPPER_BELT] = {
        MotorMode::Velocity,
        belt_mps / this->robot.hopper_belt.metresPerMotorTurn()};
    motors[HOPPER_ACTUATOR] = {
        MotorMode::Velocity,
        this->hopperRate(command, states) / hopper_travel_rad};
    return motors;
}

MotorCommands MotorMapping::stop()
{
    this->last = {};
    return {};
}

double MotorMapping::ramp(double wanted_mps, double last_mps, double step_s)
    const
{
    const double most = this->params.max_acceleration_mpss * step_s;
    return last_mps + std::clamp(wanted_mps - last_mps, -most, most);
}

double MotorMapping::hopperRate(
    const RobotCommand& command,
    const MotorStates& states) const
{
    const double angle_rad = hopperAngle(this->robot, states);
    double rate_radps = 0.;

    if (command.hopper_mode == HopperMode::Rate)
    {
        rate_radps = command.hopper_value;
    }
    else if (command.hopper_mode == HopperMode::Angle)
    {
        rate_radps =
            (command.hopper_value - angle_rad) * this->params.hopper_gain_per_s;
    }

    rate_radps = std::clamp(
        rate_radps,
        -this->params.max_hopper_rate_radps,
        this->params.max_hopper_rate_radps);

    // Not against the ends
    const bool is_at_bottom = angle_rad <= this->robot.hopper_lowest_rad;
    const bool is_at_top = angle_rad >= this->robot.hopper_highest_rad;
    if ((is_at_bottom && rate_radps < 0.) || (is_at_top && rate_radps > 0.))
    {
        return 0.;
    }

    return rate_radps;
}

}  // namespace lance::control
