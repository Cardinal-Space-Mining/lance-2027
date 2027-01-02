// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Perception from the inputs to the terrain grid, without ROS. The node, the
// offline replay and the tests all run this same class.
//
//   scan ─► odometry ─► alignment ─► map ─► terrain ─► rock layer ─► grid
//            (where)     (in which    (what     (what it    (what the
//                         arena)      is there) costs)      rules miss)

#pragma once

#include <optional>

#include "common/params.hpp"
#include "lidar/imu_sample.hpp"
#include "lidar/scan.hpp"
#include "perception/alignment/alignment.hpp"
#include "perception/map/sparse_map.hpp"
#include "perception/odometry/odometry.hpp"
#include "perception/terrain.hpp"
#include "robot/robot_model.hpp"


namespace lance::perception
{

struct PerceptionParams
{
    OdometryParams odometry;
    AlignmentParams alignment;
    SparseMapParams map;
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
    void addImu(const lidar::ImuSample& sample);
    void addScan(const lidar::Scan& scan);

    const PoseEstimate& pose() const { return this->estimate; }
    /* The LiDAR is covered, or sees nothing but a wall. */
    bool isBlind() const { return this->odometry.isBlind(); }
    const SparseMap& map() const { return this->sparse_map; }
    const TerrainGrid& terrain() const { return this->grid; }

    void resetMap();
    /* Also the alignment: how far the robot went in the meantime nobody knows. */
    void resetOdometry();
    /* Looks for the boards again. */
    void resetAlignment();

protected:
    void startOverIfLost(int64_t stamp_ns);
    void align(const lidar::Scan& scan);
    void updateMap();
    void updateTerrain();
    void clearGrid();
    void updateHeights();
    void updateCosts();

protected:
    const PerceptionParams params;

    Odometry odometry;
    std::optional<int64_t> lost_since_ns;
    Alignment alignment;
    PoseEstimate estimate;
    SparseMap sparse_map;
    TerrainGrid grid;
};

}  // namespace lance::perception
