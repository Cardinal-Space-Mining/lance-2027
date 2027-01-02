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
#include "perception/terrain/terrain.hpp"
#include "robot/robot_model.hpp"


namespace lance::perception
{

struct PerceptionParams
{
    OdometryParams odometry;
    AlignmentParams alignment;
    SparseMapParams map;
    TerrainParams terrain;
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
    /* The middle of what reflects, from the robot: where the boards are, also
     * from too far away to measure them. */
    std::optional<Eigen::Vector2d> reflectors;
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
    /* New with every fifth scan. */
    const TerrainGrid& terrain() const { return this->ground.grid(); }

    void resetMap();
    /* Also the alignment: how far the robot went in the meantime nobody knows. */
    void resetOdometry();
    /* Looks for the boards again. */
    void resetAlignment();

protected:
    void startOverIfLost(int64_t stamp_ns);
    void align(const lidar::Scan& scan);
    void lookForReflectors(const lidar::Scan& scan);
    void updateMap();
    void updateTerrain();

protected:
    const PerceptionParams params;

    Odometry odometry;
    std::optional<int64_t> lost_since_ns;
    Alignment alignment;
    PoseEstimate estimate;
    SparseMap sparse_map;
    Terrain ground;
    uint32_t num_scans{0};  // in the map
};

}  // namespace lance::perception
