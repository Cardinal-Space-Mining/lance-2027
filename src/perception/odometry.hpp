// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Where the robot is since it was switched on, by matching every scan with what
// was seen before. The idea is that of Direct LiDAR Odometry (Chen, Lopez et al.,
// 2022): scans kept from places along the way, the keyframes, are the map.

#pragma once

#include <memory>
#include <vector>

#include <Eigen/Geometry>

#include "common/params.hpp"
#include "lidar/imu_sample.hpp"
#include "lidar/scan.hpp"
#include "perception/orientation_track.hpp"
#include "perception/registration.hpp"
#include "perception/surfaces.hpp"
#include "robot/robot_model.hpp"


namespace lance::perception
{

struct OdometryParams
{
    double scan_cell_m{0.06};
    double map_cell_m{0.08};
    double max_match_distance_m{0.25};
    double robust_distance_m{0.02};
    double keyframe_distance_m{0.4};
    double keyframe_turn_deg{60.};
    int num_keyframes_matched{8};

    void describe(ParamSet& set);
};

class Odometry
{
public:
    Odometry(const RobotModel& robot, const OdometryParams& params);

public:
    void addImu(const lidar::ImuSample& sample);
    /* False if the scan couldn't be used: then nothing has changed. */
    bool addScan(const lidar::Scan& scan);
    /* Forgets what it matches with, not where it is. */
    void startAgain();

    /* Level if the IMU is there, with x ahead at the first scan. */
    const Eigen::Isometry3d& odomFromBase() const { return this->pose; }
    /* In the robot's frame, over the last few scans. */
    const Eigen::Vector3d& velocityMps() const { return this->velocity; }
    /* What the last scan saw, in the robot's frame at its stamp. */
    const Points& scanPoints() const { return this->points; }

protected:
    /* A scan that the next ones are matched with. */
    struct Keyframe
    {
        Eigen::Vector3d place;
        Surfaces surfaces;  // in the frame of the odometry
    };

    /* Something to match with. */
    struct Target
    {
        Surfaces surfaces;
        PointTree tree;

        explicit Target(Points points);
        explicit Target(Surfaces surfaces);
    };

protected:
    Points pointsAtStamp(const lidar::Scan& scan) const;
    Eigen::Isometry3d levelPose(int64_t stamp_ns) const;
    Eigen::Isometry3d findPose(const Surfaces& seen, int64_t stamp_ns);
    void moveTo(const Eigen::Isometry3d& pose, int64_t stamp_ns);
    void chooseMap(const Eigen::Vector3d& place);
    bool isNewView() const;
    void addKeyframe(const Surfaces& scan);

protected:
    const OdometryParams params;
    const Eigen::Isometry3d base_from_lidar;
    const Eigen::AlignedBox3f own_body;
    OrientationTrack orientations;

    // --- Since the last scan ---
    int64_t stamp_ns{0};
    Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};
    Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
    Points points;
    std::unique_ptr<Target> last_scan;

    // --- The map ---
    std::vector<Keyframe> keyframes;
    Eigen::Matrix3d last_keyframe_turn{Eigen::Matrix3d::Identity()};
    std::vector<size_t> matched_keyframes;
    std::unique_ptr<Target> map;
};

}  // namespace lance::perception
