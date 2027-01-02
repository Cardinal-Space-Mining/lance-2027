// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Where the robot is since it was switched on, by matching every scan with what
// was seen before. The idea is that of Direct LiDAR Odometry (Chen, Lopez et al.,
// 2022): scans kept from places along the way, the keyframes, are the map.

#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include <Eigen/Geometry>

#include "common/params.hpp"
#include "lidar/imu_sample.hpp"
#include "lidar/scan.hpp"
#include "perception/odometry/orientation_track.hpp"
#include "perception/odometry/registration.hpp"
#include "perception/odometry/surfaces.hpp"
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
    double keyframe_fit{0.6};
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
    /* Whether that was because the LiDAR sees too little: it is covered, or so
     * close to a wall that it sees nothing else. */
    bool isBlind() const { return this->is_blind; }
    /* Forgets what it matches with, not where it is. */
    void startAgain();

    /* Level if the IMU is there, with x ahead at the first scan. */
    const Eigen::Isometry3d& odomFromBase() const { return this->pose; }
    /* In the robot's frame, over the last few scans. */
    const Eigen::Vector3d& velocityMps() const { return this->velocity; }
    /* What the last scan saw, in the robot's frame at its stamp. */
    const Points& scanPoints() const { return this->points; }
    /* The beam that each of them came back on. */
    const std::vector<uint16_t>& scanBeams() const { return this->beams; }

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
    std::vector<uint16_t> usableBeams(const lidar::Scan& scan) const;
    Points pointsAtStamp(
        const lidar::Scan& scan,
        const std::vector<uint16_t>& beams) const;
    Eigen::Isometry3d levelPose(int64_t stamp_ns) const;
    std::optional<Eigen::Isometry3d> findPose(
        const Surfaces& seen,
        int64_t stamp_ns);
    Registration matchNear(const Surfaces& seen, const Eigen::Isometry3d& guess)
        const;
    std::optional<Eigen::Isometry3d> lookAround(
        const Surfaces& seen,
        const Eigen::Isometry3d& guess,
        double max_way_m);
    MatchLimits matchLimits() const;
    void moveTo(const Eigen::Isometry3d& pose, int64_t stamp_ns);
    void chooseMap(const Eigen::Vector3d& place, size_t num_keyframes);
    bool isNewView() const;
    void addKeyframe(const Surfaces& scan);

protected:
    const OdometryParams params;
    const double max_speed_mps;
    const Eigen::Isometry3d base_from_lidar;
    const Eigen::AlignedBox3f own_body;
    OrientationTrack orientations;

    // --- Since the last scan ---
    int64_t stamp_ns{0};
    std::optional<Eigen::Quaterniond> orientation;  // by the IMU
    double fit{1.};  // how much of it lay on the map
    bool is_blind{false};
    Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};
    Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
    Points points;
    std::vector<uint16_t> beams;

    // --- The map ---
    std::vector<Keyframe> keyframes;
    std::vector<size_t> matched_keyframes;
    std::unique_ptr<Target> map;
};

}  // namespace lance::perception
