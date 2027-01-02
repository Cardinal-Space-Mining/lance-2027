// Cardinal Space Mining Club, LANCE 2027. MIT license.

// What goes between the modules, without ROS. The nodes translate to and from
// messages (common/ros/convert.hpp).

#pragma once

#include <array>
#include <cstdint>

#include "robot/robot_model.hpp"


namespace lance
{

enum class HopperMode : uint8_t
{
    Hold = 0,
    Rate = 1,
    Angle = 2
};

/* What the robot should do, whoever says so. Default: nothing. */
struct RobotCommand
{
    double drive_speed_mps{0.};
    double turn_rate_radps{0.};
    double trencher_speed_mps{0.};
    double hopper_belt_speed_mps{0.};
    HopperMode hopper_mode{HopperMode::Hold};
    double hopper_value{0.};  // rad or rad/s, up is positive
};

/* Bits of a motor's faults. The same as in MotorState.msg. */
enum MotorFault : uint16_t
{
    FAULT_HARDWARE = 1,
    FAULT_TOO_HOT = 2,
    FAULT_UNDERVOLTAGE = 4,
    FAULT_STATOR_LIMIT = 8,
    FAULT_SUPPLY_LIMIT = 16,
    FAULT_REBOOTED = 32
};

/* Without a connection: where it was last, and no speed or current, as nothing
 * drives it then. */
struct MotorState
{
    double position_turns{0.};
    double velocity_rps{0.};
    double supply_current_a{0.};
    double stator_current_a{0.};
    double temperature_c{0.};
    uint16_t faults{0};
    uint16_t past_faults{0};
    bool is_connected{false};
};

struct MotorStates
{
    int64_t stamp_ns{0};
    double bus_voltage_v{0.};
    std::array<MotorState, NUM_MOTORS> motors{};
};

enum class MotorMode : uint8_t
{
    Off = 0,
    Velocity = 1,
    Voltage = 2
};

struct MotorCommand
{
    MotorMode mode{MotorMode::Off};
    double value{0.};
};

using MotorCommands = std::array<MotorCommand, NUM_MOTORS>;

/* The actuator reports 0 (lowest) to 1 (highest). */
inline double hopperAngle(const RobotModel& robot, const MotorStates& states)
{
    return robot.hopper_lowest_rad +
           states.motors[HOPPER_ACTUATOR].position_turns *
               (robot.hopper_highest_rad - robot.hopper_lowest_rad);
}

}  // namespace lance
