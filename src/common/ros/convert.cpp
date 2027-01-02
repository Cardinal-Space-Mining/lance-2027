// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "common/ros/convert.hpp"

#include <algorithm>


namespace lance
{

namespace
{

constexpr float toFloat(double value) { return static_cast<float>(value); }

Eigen::Isometry3d toIsometry(
    double x_m,
    double y_m,
    double z_m,
    const geometry_msgs::msg::Quaternion& turn)
{
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translate(Eigen::Vector3d{x_m, y_m, z_m});
    pose.rotate(fromMsg(turn));
    return pose;
}

geometry_msgs::msg::Quaternion toQuaternion(const Eigen::Isometry3d& pose)
{
    const Eigen::Quaterniond turn{pose.linear()};
    geometry_msgs::msg::Quaternion msg;
    msg.w = turn.w();
    msg.x = turn.x();
    msg.y = turn.y();
    msg.z = turn.z();
    return msg;
}

}  // namespace


int64_t toNs(const builtin_interfaces::msg::Time& stamp)
{
    return static_cast<int64_t>(stamp.sec) * 1'000'000'000LL + stamp.nanosec;
}

builtin_interfaces::msg::Time toStamp(int64_t time_ns)
{
    builtin_interfaces::msg::Time stamp;
    stamp.sec = static_cast<int32_t>(time_ns / 1'000'000'000LL);
    stamp.nanosec = static_cast<uint32_t>(time_ns % 1'000'000'000LL);
    return stamp;
}


Eigen::Quaterniond fromMsg(const geometry_msgs::msg::Quaternion& msg)
{
    return Eigen::Quaterniond{msg.w, msg.x, msg.y, msg.z}.normalized();
}


lidar::Scan fromMsg(const LidarScanMsg& msg)
{
    lidar::Scan scan;
    scan.stamp_ns = toNs(msg.header.stamp);
    scan.range_mm = msg.range_mm;
    scan.intensity = msg.intensity;
    scan.flags = msg.flags;
    return scan;
}

ImuMsg toMsg(const lidar::ImuSample& sample)
{
    const auto toVector = [](const Eigen::Vector3d& from)
    {
        geometry_msgs::msg::Vector3 to;
        to.x = from.x();
        to.y = from.y();
        to.z = from.z();
        return to;
    };

    ImuMsg msg;
    msg.header.stamp = toStamp(sample.stamp_ns);
    msg.header.frame_id = "lidar_link";
    msg.linear_acceleration = toVector(sample.acceleration_mps2);
    msg.angular_velocity = toVector(sample.turn_rate_radps);
    msg.orientation.w = sample.orientation.w();
    msg.orientation.x = sample.orientation.x();
    msg.orientation.y = sample.orientation.y();
    msg.orientation.z = sample.orientation.z();
    return msg;
}

lidar::ImuSample fromMsg(const ImuMsg& msg)
{
    const auto& acceleration = msg.linear_acceleration;
    const auto& turn_rate = msg.angular_velocity;
    return {
        .stamp_ns = toNs(msg.header.stamp),
        .acceleration_mps2 = {acceleration.x, acceleration.y, acceleration.z},
        .turn_rate_radps = {   turn_rate.x,    turn_rate.y,    turn_rate.z},
        .orientation = fromMsg(msg.orientation)
    };
}

LidarScanMsg toMsg(const lidar::Scan& scan)
{
    LidarScanMsg msg;
    msg.header.stamp = toStamp(scan.stamp_ns);
    msg.header.frame_id = "lidar_link";
    msg.range_mm = scan.range_mm;
    msg.intensity = scan.intensity;
    msg.flags = scan.flags;
    return msg;
}


static_assert(
    FAULT_HARDWARE == MotorStateMsg::FAULT_HARDWARE &&
    FAULT_TOO_HOT == MotorStateMsg::FAULT_TOO_HOT &&
    FAULT_UNDERVOLTAGE == MotorStateMsg::FAULT_UNDERVOLTAGE &&
    FAULT_STATOR_LIMIT == MotorStateMsg::FAULT_STATOR_LIMIT &&
    FAULT_SUPPLY_LIMIT == MotorStateMsg::FAULT_SUPPLY_LIMIT &&
    FAULT_REBOOTED == MotorStateMsg::FAULT_REBOOTED);

MotorStates fromMsg(const MotorStatesMsg& msg)
{
    MotorStates states;
    states.stamp_ns = toNs(msg.header.stamp);
    states.bus_voltage_v = msg.bus_voltage_v;

    for (size_t i = 0; i < NUM_MOTORS; i++)
    {
        const MotorStateMsg& from = msg.motors[i];
        MotorState& to = states.motors[i];
        to.position_turns = from.position_turns;
        to.velocity_rps = from.velocity_rps;
        to.supply_current_a = from.supply_current_a;
        to.stator_current_a = from.stator_current_a;
        to.temperature_c = from.temperature_c;
        to.faults = from.faults;
        to.past_faults = from.past_faults;
        to.is_connected = from.is_connected;
    }

    return states;
}

MotorStatesMsg toMsg(const MotorStates& states)
{
    MotorStatesMsg msg;
    msg.header.stamp = toStamp(states.stamp_ns);
    msg.bus_voltage_v = toFloat(states.bus_voltage_v);

    for (size_t i = 0; i < NUM_MOTORS; i++)
    {
        const MotorState& from = states.motors[i];
        MotorStateMsg& to = msg.motors[i];
        to.position_turns = toFloat(from.position_turns);
        to.velocity_rps = toFloat(from.velocity_rps);
        to.supply_current_a = toFloat(from.supply_current_a);
        to.stator_current_a = toFloat(from.stator_current_a);
        to.temperature_c = toFloat(from.temperature_c);
        to.faults = from.faults;
        to.past_faults = from.past_faults;
        to.is_connected = from.is_connected;
    }

    return msg;
}


MotorCommands fromMsg(const MotorCommandsMsg& msg)
{
    MotorCommands commands;

    for (size_t i = 0; i < NUM_MOTORS; i++)
    {
        commands[i] = {static_cast<MotorMode>(msg.mode[i]), msg.value[i]};
    }

    return commands;
}

MotorCommandsMsg toMsg(const MotorCommands& commands)
{
    MotorCommandsMsg msg;

    for (size_t i = 0; i < NUM_MOTORS; i++)
    {
        msg.mode[i] = static_cast<uint8_t>(commands[i].mode);
        msg.value[i] = toFloat(commands[i].value);
    }

    return msg;
}


RobotCommand fromMsg(const RobotCommandMsg& msg)
{
    return {
        msg.drive_speed_mps,
        msg.turn_rate_radps,
        msg.trencher_speed_mps,
        msg.hopper_belt_speed_mps,
        static_cast<HopperMode>(msg.hopper_mode),
        msg.hopper_value};
}

RobotCommandMsg toMsg(const RobotCommand& command)
{
    RobotCommandMsg msg;
    msg.drive_speed_mps = toFloat(command.drive_speed_mps);
    msg.turn_rate_radps = toFloat(command.turn_rate_radps);
    msg.trencher_speed_mps = toFloat(command.trencher_speed_mps);
    msg.hopper_belt_speed_mps = toFloat(command.hopper_belt_speed_mps);
    msg.hopper_mode = static_cast<uint8_t>(command.hopper_mode);
    msg.hopper_value = toFloat(command.hopper_value);
    return msg;
}


perception::PoseEstimate fromMsg(const PoseEstimateMsg& msg)
{
    perception::PoseEstimate pose;
    pose.stamp_ns = toNs(msg.header.stamp);
    pose.odom_from_base = toIsometry(
        msg.odom_from_base.position.x,
        msg.odom_from_base.position.y,
        msg.odom_from_base.position.z,
        msg.odom_from_base.orientation);
    pose.map_from_odom = toIsometry(
        msg.map_from_odom.translation.x,
        msg.map_from_odom.translation.y,
        msg.map_from_odom.translation.z,
        msg.map_from_odom.rotation);
    pose.is_tracking = msg.is_tracking;
    pose.is_aligned = msg.is_aligned;
    pose.position_error_m = msg.position_error_m;
    pose.heading_error_rad = msg.heading_error_rad;
    pose.num_resets = msg.resets;

    if (msg.sees_reflectors)
    {
        pose.reflectors = {msg.reflectors_x_m, msg.reflectors_y_m};
    }

    return pose;
}

PoseEstimateMsg toMsg(const perception::PoseEstimate& pose)
{
    PoseEstimateMsg msg;
    msg.header.stamp = toStamp(pose.stamp_ns);
    msg.header.frame_id = "odom";
    const Eigen::Vector3d at = pose.odom_from_base.translation();
    msg.odom_from_base.position.x = at.x();
    msg.odom_from_base.position.y = at.y();
    msg.odom_from_base.position.z = at.z();
    msg.odom_from_base.orientation = toQuaternion(pose.odom_from_base);
    const Eigen::Vector3d origin = pose.map_from_odom.translation();
    msg.map_from_odom.translation.x = origin.x();
    msg.map_from_odom.translation.y = origin.y();
    msg.map_from_odom.translation.z = origin.z();
    msg.map_from_odom.rotation = toQuaternion(pose.map_from_odom);
    msg.is_tracking = pose.is_tracking;
    msg.is_aligned = pose.is_aligned;
    msg.position_error_m = toFloat(pose.position_error_m);
    msg.heading_error_rad = toFloat(pose.heading_error_rad);
    msg.resets = pose.num_resets;
    msg.sees_reflectors = pose.reflectors.has_value();

    if (pose.reflectors)
    {
        msg.reflectors_x_m = toFloat(pose.reflectors->x());
        msg.reflectors_y_m = toFloat(pose.reflectors->y());
    }

    return msg;
}


perception::TerrainGrid fromMsg(const TerrainGridMsg& msg)
{
    perception::TerrainGrid grid;
    grid.stamp_ns = toNs(msg.header.stamp);
    grid.resolution_m = msg.resolution_m;
    grid.origin_m = {msg.origin_x_m, msg.origin_y_m};
    grid.size = {msg.width, msg.height};
    grid.height_mm = msg.height_mm;
    grid.num_hits = msg.num_hits;
    grid.cost = msg.cost;
    grid.kind = msg.kind;
    return grid;
}

TerrainGridMsg toMsg(const perception::TerrainGrid& grid)
{
    TerrainGridMsg msg;
    msg.header.stamp = toStamp(grid.stamp_ns);
    msg.header.frame_id = "odom";
    msg.resolution_m = toFloat(grid.resolution_m);
    msg.origin_x_m = toFloat(grid.origin_m.x());
    msg.origin_y_m = toFloat(grid.origin_m.y());
    msg.width = static_cast<uint16_t>(grid.size.x());
    msg.height = static_cast<uint16_t>(grid.size.y());
    msg.height_mm = grid.height_mm;
    msg.num_hits = grid.num_hits;
    msg.cost = grid.cost;
    msg.kind = grid.kind;
    return msg;
}

PlanarPoseMsg toMsg(const Pose2& pose)
{
    PlanarPoseMsg msg;
    msg.x_m = toFloat(pose.x_m);
    msg.y_m = toFloat(pose.y_m);
    msg.heading_rad = toFloat(pose.heading_rad);
    return msg;
}

}  // namespace lance
