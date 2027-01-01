// Cardinal Space Mining Club, LANCE 2027. MIT license.

// All motors behind one interface: the real ones, or a stand-in.

#pragma once

#include <memory>

#include "robot/robot_state.hpp"


namespace lance::motors
{

class MotorBank
{
public:
    virtual ~MotorBank() = default;

public:
    virtual void send(const MotorCommands& commands) = 0;
    virtual MotorStates read(double step_s) = 0;
    virtual std::string problem() const { return ""; }
};

/* Motors that turn freely: no load, no heat. For source:=bench. LunaSIM has
 * the realistic ones. */
std::unique_ptr<MotorBank> makeBenchMotors(const RobotModel& robot);

/* Kraken X44/X60 on Talon FX and the actuator on a Talon FXS, over CAN. Null if
 * this build has no Phoenix 6 (it only exists for Linux: README.md). */
std::unique_ptr<MotorBank> makePhoenixMotors(
    const RobotModel& robot,
    const std::string& canbus,
    double most_current_a);

}  // namespace lance::motors
