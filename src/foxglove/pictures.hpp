// Cardinal Space Mining Club, LANCE 2027. MIT license.

// What Foxglove can draw, made from what it can't: clouds, lines and boxes in
// frames, a picture of the scan, and words instead of numbers.
//
// Frames: map (the arena) > odom > base_link > lidar_link, hopper.
// With a simulated run also map > true_base_link.

#pragma once

#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <lance_msgs/msg/autonomy_state.hpp>
#include <lance_msgs/msg/control_state.hpp>

#include "lidar/scan.hpp"
#include "perception/pipeline.hpp"
#include "robot/arena.hpp"
#include "robot/robot_model.hpp"
#include "robot/robot_state.hpp"


namespace lance::foxglove
{

using AutonomyStateMsg = lance_msgs::msg::AutonomyState;
using ControlStateMsg = lance_msgs::msg::ControlState;
using CloudMsg = sensor_msgs::msg::PointCloud2;
using ImageMsg = sensor_msgs::msg::Image;
using MarkersMsg = visualization_msgs::msg::MarkerArray;
using PathMsg = nav_msgs::msg::Path;
using FramesMsg = tf2_msgs::msg::TFMessage;
using TransformMsg = geometry_msgs::msg::TransformStamped;

// --- Clouds and pictures ---

/* Grey by intensity, and coloured where a return is taken for something else than
 * ground: see COLOUR_ in the source. */
CloudMsg drawScan(const lidar::Scan& scan);
/* As the sensor sees it, the robot's front in the middle, near is bright. */
ImageMsg drawRangeImage(const lidar::Scan& scan);
CloudMsg drawMap(const perception::SparseMap& map, int64_t stamp_ns);
/* Every cell that was seen, at its height, coloured by what it is. */
CloudMsg drawGround(const perception::TerrainGrid& grid);

// --- Lines and boxes ---

MarkersMsg drawArena(const Arena& arena, int64_t stamp_ns);
MarkersMsg drawRobot(const RobotModel& robot, int64_t stamp_ns);
/* Only its outline, where the simulator knows that it is. */
MarkersMsg drawTrueRobot(const RobotModel& robot, int64_t stamp_ns);
MarkersMsg drawThoughts(const std::string& text, int64_t stamp_ns);
PathMsg drawRoute(const AutonomyStateMsg& autonomy);
MarkersMsg drawWay(
    const std::vector<Eigen::Vector3d>& places,
    int64_t stamp_ns);

// --- Frames ---

TransformMsg toFrame(
    const char* parent,
    const char* child,
    const Eigen::Isometry3d& place,
    int64_t stamp_ns);
TransformMsg
    hopperFrame(const RobotModel& robot, double angle_rad, int64_t stamp_ns);

// --- Words ---

/* What the robot is doing and why: "autonomy, drive to dig: driving". */
std::string describeOperation(
    const ControlStateMsg& control,
    const AutonomyStateMsg& autonomy);
/* "too hot, stator limit" */
std::string describeFaults(const MotorState& motor);

}  // namespace lance::foxglove
