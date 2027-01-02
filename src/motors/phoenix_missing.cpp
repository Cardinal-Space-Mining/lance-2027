// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Instead of phoenix_motors.cpp where Phoenix 6 isn't installed: Macs, CI.

#include "motors/motor_bank.hpp"


namespace lance::motors
{

std::unique_ptr<MotorBank> makePhoenixMotors(
    const RobotModel& /* robot */,
    const std::string& /* canbus */,
    double /* most_current_a */)
{
    return nullptr;
}

}  // namespace lance::motors
