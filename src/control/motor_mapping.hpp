// Cardinal Space Mining Club, LANCE 2027. MIT license.

// From what the robot should do to what each motor is told, within what the
// robot can do. The last step before the motors, for drivers and autonomy
// alike.

#pragma once

#include "common/params.hpp"
#include "robot/robot_state.hpp"


namespace lance::control
{

struct MappingParams
{
    double max_acceleration_mpss{0.8};
    double hopper_gain_per_s{6.};
    double max_hopper_rate_radps{0.05};

    void describe(ParamSet& set);
};

class MotorMapping
{
public:
    MotorMapping(const RobotModel& robot, const MappingParams& params) :
        robot{robot},
        params{params}
    {
    }

public:
    MotorCommands map(
        const RobotCommand& command,
        const MotorStates& states,
        double step_s);

    /* All motors off, and the next start ramps up from rest. */
    MotorCommands stop();

protected:
    double ramp(double wanted_mps, double last_mps, double step_s) const;
    double hopperRate(const RobotCommand& command, const MotorStates& states)
        const;

protected:
    const RobotModel& robot;
    const MappingParams& params;
    TrackSpeeds last;
};

}  // namespace lance::control
