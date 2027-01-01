// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Perception from the inputs to the terrain grid, without ROS. The node, the
// offline replay and the tests all run this same class.
//
//   scan ─► odometry ─► alignment ─► map ─► terrain ─► rock layer ─► grid
//            (where)     (in which    (what     (what it    (what the
//                         arena)      is there) costs)      rules miss)

#pragma once

#include "common/geometry.hpp"
#include "common/params.hpp"
#include "lidar/scan.hpp"
#include "perception/terrain.hpp"
#include "robot/robot_state.hpp"


namespace lance::perception
{

struct PerceptionParams
{
    double map_range_m{4.};
    double grid_resolution_m{0.05};
    double grid_size_m{12.};
    double rock_step_m{0.055};
    bool use_rock_layer{false};

    void describe(ParamSet& set);
};

struct PoseEstimate
{
    int64_t stamp_ns{0};
    Eigen::Isometry3d odom_from_base{Eigen::Isometry3d::Identity()};
    Eigen::Isometry3d map_from_odom{Eigen::Isometry3d::Identity()};
    bool is_tracking{false};
    bool is_aligned{false};
    double position_error_m{0.};
    double heading_error_rad{0.};
    uint32_t num_resets{0};
};

class Pipeline
{
public:
    Pipeline(const RobotModel& robot, const PerceptionParams& params);

public:
    void addMotors(const MotorStates& states);
    void addOrientation(const Eigen::Quaterniond& world_from_lidar);
    void addScan(const lidar::Scan& scan);

    const PoseEstimate& pose() const { return this->estimate; }
    const TerrainGrid& terrain() const { return this->grid; }

    void resetMap();
    void resetOdometry();

protected:
    void insertIntoMap(const lidar::Scan& scan);
    void updateCosts();
    double imuHeading() const;  // since the first sample

protected:
    const RobotModel& robot;
    const PerceptionParams params;
    const Eigen::Isometry3d base_from_lidar;

    PoseEstimate estimate;
    TerrainGrid grid;

    Eigen::Matrix3d turned{Eigen::Matrix3d::Identity()};  // by the IMU
    bool has_imu{false};
    double first_heading_rad{0.};
    Pose2 dead_reckoning;
    int64_t last_motor_stamp_ns{0};
};

}  // namespace lance::perception
