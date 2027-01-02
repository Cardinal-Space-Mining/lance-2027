// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Every topic, once. Names say who publishes: /perception/... comes from
// perception. Mission control's own copies start with /station.

#pragma once

#include <rclcpp/qos.hpp>


namespace lance::topics
{

inline constexpr char LIDAR_SCAN[] = "/lidar/scan";
inline constexpr char LIDAR_IMU[] = "/lidar/imu";
inline constexpr char MOTOR_STATES[] = "/motors/states";
inline constexpr char MOTOR_COMMANDS[] = "/motors/commands";
inline constexpr char CONTROL_STATE[] = "/control/state";
inline constexpr char AUTONOMY_STATE[] = "/autonomy/state";
inline constexpr char PERCEPTION_POSE[] = "/perception/pose";
inline constexpr char PERCEPTION_TERRAIN[] = "/perception/terrain";
inline constexpr char PERCEPTION_SURFACE[] = "/perception/surface";
inline constexpr char PERCEPTION_RESET[] = "/perception/reset";
inline constexpr char OPERATOR_INPUT[] = "/operator/input";
inline constexpr char NODE_STATUS[] = "/status";
inline constexpr char PROFILE[] = "/profile";

/* The simulator's LiDAR, which doesn't know ghosts and dust from the rest. */
inline constexpr char SIM_SCAN[] = "/sim/scan";

inline constexpr char STATION_VIEW[] = "/station/view";
inline constexpr char STATION_STATS[] = "/station/stats";
inline constexpr char STATION_LINK[] = "/station/link";

/* Newest counts, a lost one doesn't matter: nearly everything. */
inline rclcpp::QoS newest() { return rclcpp::QoS{1}.best_effort(); }

/* Each one counts: IMU samples, status changes. */
inline rclcpp::QoS every() { return rclcpp::QoS{100}.best_effort(); }

}  // namespace lance::topics
