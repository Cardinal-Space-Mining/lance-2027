// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Between messages and the structs that the modules use. Only nodes need it.

#pragma once

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <rclcpp/time.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <lance_msgs/msg/lidar_scan.hpp>
#include <lance_msgs/msg/motor_commands.hpp>
#include <lance_msgs/msg/motor_states.hpp>
#include <lance_msgs/msg/planar_pose.hpp>
#include <lance_msgs/msg/pose_estimate.hpp>
#include <lance_msgs/msg/robot_command.hpp>
#include <lance_msgs/msg/terrain_grid.hpp>

#include "lidar/imu_sample.hpp"
#include "lidar/scan.hpp"
#include "perception/pipeline.hpp"
#include "robot/robot_state.hpp"


namespace lance
{

using ImuMsg = sensor_msgs::msg::Imu;
using LidarScanMsg = lance_msgs::msg::LidarScan;
using MotorCommandsMsg = lance_msgs::msg::MotorCommands;
using MotorStateMsg = lance_msgs::msg::MotorState;
using MotorStatesMsg = lance_msgs::msg::MotorStates;
using PlanarPoseMsg = lance_msgs::msg::PlanarPose;
using PoseEstimateMsg = lance_msgs::msg::PoseEstimate;
using RobotCommandMsg = lance_msgs::msg::RobotCommand;
using TerrainGridMsg = lance_msgs::msg::TerrainGrid;

int64_t toNs(const builtin_interfaces::msg::Time& stamp);
builtin_interfaces::msg::Time toStamp(int64_t time_ns);

Eigen::Quaterniond fromMsg(const geometry_msgs::msg::Quaternion& msg);
lidar::Scan fromMsg(const LidarScanMsg& msg);
lidar::ImuSample fromMsg(const ImuMsg& msg);
MotorStates fromMsg(const MotorStatesMsg& msg);
MotorCommands fromMsg(const MotorCommandsMsg& msg);
RobotCommand fromMsg(const RobotCommandMsg& msg);
perception::PoseEstimate fromMsg(const PoseEstimateMsg& msg);
perception::TerrainGrid fromMsg(const TerrainGridMsg& msg);

LidarScanMsg toMsg(const lidar::Scan& scan);
ImuMsg toMsg(const lidar::ImuSample& sample);
MotorStatesMsg toMsg(const MotorStates& states);
MotorCommandsMsg toMsg(const MotorCommands& commands);
RobotCommandMsg toMsg(const RobotCommand& command);
PoseEstimateMsg toMsg(const perception::PoseEstimate& pose);
TerrainGridMsg toMsg(const perception::TerrainGrid& grid);
PlanarPoseMsg toMsg(const Pose2& pose);

}  // namespace lance
