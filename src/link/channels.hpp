// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Everything that crosses the radio link. What isn't in this table can't: there
// is no other path between the robot and mission control.
//
// Every Mbps costs 30 points (guidebook 17.1.4), so each channel has a budget,
// checked by `pixi run replay` on recordings. Mission control works out
// everything else from these: its own map, plots, energy, score.
//
// Before adding a line: can mission control compute it from what it gets?

#pragma once

#include <array>
#include <cstdint>
#include <string_view>

#include "common/ros/topics.hpp"


namespace lance::link
{

enum class Direction : uint8_t
{
    Down,  // robot to mission control
    Up
};

enum class Encoding : uint8_t
{
    Plain,    // as ROS serializes it, compressed with the rest of the frame
    Scan,     // distances and flags only
    Imu,      // 24 bytes a sample instead of 330
    Terrain,  // costs and kinds, no heights: mission control has its own
};

struct Channel
{
    uint8_t id;  // on the wire; never reuse one
    const char* topic;
    const char* type;
    Direction direction;
    Encoding encoding;
    double max_hz;      // 0: every message, several per frame if need be
    bool starts_frame;  // sends the frame at once, the others ride along
    double budget_kbps;
};

// clang-format off
inline constexpr std::array<Channel, 9> CHANNELS{{
    // id, topic, type, direction, encoding, at most Hz, starts a frame, kbps
    {1, topics::LIDAR_SCAN, "lance_msgs/msg/LidarScan",
        Direction::Down, Encoding::Scan, 20., true, 600.},
    {2, topics::LIDAR_IMU, "sensor_msgs/msg/Imu",
        Direction::Down, Encoding::Imu, 0., false, 25.},
    {3, topics::MOTOR_STATES, "lance_msgs/msg/MotorStates",
        Direction::Down, Encoding::Plain, 20., false, 30.},
    {4, topics::PERCEPTION_POSE, "lance_msgs/msg/PoseEstimate",
        Direction::Down, Encoding::Plain, 5., false, 8.},
    {5, topics::CONTROL_STATE, "lance_msgs/msg/ControlState",
        Direction::Down, Encoding::Plain, 5., false, 5.},
    {6, topics::AUTONOMY_STATE, "lance_msgs/msg/AutonomyState",
        Direction::Down, Encoding::Plain, 2., false, 15.},
    {7, topics::PERCEPTION_TERRAIN, "lance_msgs/msg/TerrainGrid",
        Direction::Down, Encoding::Terrain, 0.5, false, 30.},
    {8, topics::NODE_STATUS, "lance_msgs/msg/NodeStatus",
        Direction::Down, Encoding::Plain, 0., false, 5.},
    {20, topics::OPERATOR_INPUT, "lance_msgs/msg/OperatorInput",
        Direction::Up, Encoding::Plain, 20., true, 25.},
}};
// clang-format on

constexpr double totalBudgetKbps()
{
    double total_kbps = 0.;

    for (const Channel& channel : CHANNELS)
    {
        total_kbps += channel.budget_kbps;
    }

    return total_kbps;
}
static_assert(totalBudgetKbps() <= 800., "over 24 points: make room first");

inline const Channel* findChannel(uint8_t id)
{
    for (const Channel& channel : CHANNELS)
    {
        if (channel.id == id)
        {
            return &channel;
        }
    }

    return nullptr;
}

}  // namespace lance::link
