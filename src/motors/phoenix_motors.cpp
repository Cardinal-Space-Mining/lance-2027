// Cardinal Space Mining Club, LANCE 2027. MIT license.

// TO PORT from lance-2026 phoenix-driver/src/lance2 (phx6_base, phx6_driver):
// configuration with retries, status signals, fault reset after a power cycle,
// and the enable feed. Compiled only where Phoenix 6 is installed.
//
// To fix on the way:
//  - stop when a motor can't be configured (lance-2026 #98)
//  - say "not connected" instead of repeating the last reading (#99)
//  - currents and the hopper's place at 20 Hz, not 4 (#113)

#include "motors/motor_bank.hpp"


namespace lance::motors
{

std::unique_ptr<MotorBank> makePhoenixMotors(
    const RobotModel& /* robot */,
    const std::string& /* canbus */)
{
    return nullptr;
}

}  // namespace lance::motors
