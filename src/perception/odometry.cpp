// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "perception/odometry.hpp"

#include <algorithm>
#include <array>
#include <bitset>
#include <cmath>
#include <limits>
#include <numeric>

#include "common/geometry.hpp"
#include "common/profile.hpp"


namespace lance::perception
{

using Eigen::Isometry3d;
using Eigen::Vector3d;

void OdometryParams::describe(ParamSet& set)
{
    set.add(
        "scan_cell_m",
        this->scan_cell_m,
        0.02,
        0.5,
        "A scan is matched with one point for every cell of this size");
    set.add(
        "map_cell_m",
        this->map_cell_m,
        0.02,
        0.5,
        "The same for the scans that are kept as the map");
    set.add(
        "max_match_distance_m",
        this->max_match_distance_m,
        0.05,
        1.,
        "Points further than this from the map have no match");
    set.add(
        "robust_distance_m",
        this->robust_distance_m,
        0.,
        0.5,
        "A match this far off counts a quarter. 0: all count alike");
    set.add(
        "keyframe_distance_m",
        this->keyframe_distance_m,
        0.1,
        5.,
        "A scan is kept when no other was kept this close");
    set.add(
        "keyframe_turn_deg",
        this->keyframe_turn_deg,
        10.,
        180.,
        "Or after turning by this much");
    set.add(
        "num_keyframes_matched",
        this->num_keyframes_matched,
        1,
        50,
        "So many of the kept scans, the closest, are matched with");
}


/* Lost telegrams leave gaps in the turn. */
static size_t numColumnsSeen(const lidar::Scan& scan)
{
    std::bitset<lidar::NUM_COLUMNS> seen;
    for (size_t beam = 0; beam < lidar::NUM_BEAMS; beam++)
    {
        seen[beam % lidar::NUM_COLUMNS] =
            seen[beam % lidar::NUM_COLUMNS] || scan.range_mm[beam] > 0;
    }

    return seen.count();
}


Odometry::Target::Target(Points points) :
    surfaces{.points = std::move(points)},
    tree{this->surfaces.points}
{
    this->surfaces.normals = estimateNormals(this->surfaces.points, this->tree);
}

Odometry::Target::Target(Surfaces surfaces) :
    surfaces{std::move(surfaces)},
    tree{this->surfaces.points}
{
}


Odometry::Odometry(const RobotModel& robot, const OdometryParams& params) :
    params{params},
    base_from_lidar{robot.lidar_mount()},
    own_body{robot.own_body().cast<float>()}
{
}

void Odometry::addImu(const lidar::ImuSample& sample)
{
    this->orientations.add(
        sample.stamp_ns,
        sample.orientation *
            Eigen::Quaterniond{this->base_from_lidar.linear().transpose()});
}

bool Odometry::addScan(const lidar::Scan& scan)
{
    PROFILE_SCOPE("perception/odometry");

    // Less of a turn holds the robot in some directions only
    constexpr size_t LEAST_COLUMNS = lidar::NUM_COLUMNS / 2;
    constexpr size_t LEAST_POINTS = 500;

    if (scan.stamp_ns <= this->stamp_ns || numColumnsSeen(scan) < LEAST_COLUMNS)
    {
        return false;
    }

    Points points = this->pointsAtStamp(scan);
    if (points.size() < LEAST_POINTS)
    {
        return false;
    }

    const Target seen{
        thinOut(points, static_cast<float>(this->params.scan_cell_m))};

    if (this->stamp_ns == 0)
    {
        this->pose = this->levelPose(scan.stamp_ns);
    }
    else if (!this->keyframes.empty())
    {
        this->moveTo(
            this->findPose(seen.surfaces, scan.stamp_ns),
            scan.stamp_ns);
    }

    if (this->isNewView())
    {
        this->addKeyframe(seen.surfaces);
    }

    this->stamp_ns = scan.stamp_ns;
    this->points = std::move(points);
    return true;
}

void Odometry::startAgain()
{
    this->velocity.setZero();
    this->keyframes.clear();
    this->matched_keyframes.clear();
}

/* A turn of the sensor takes 50 ms, in which the robot turns by up to 4 degrees
 * and drives 2 cm. This puts every point where it was seen from at the start. */
Points Odometry::pointsAtStamp(const lidar::Scan& scan) const
{
    const auto at_stamp = this->orientations.at(scan.stamp_ns);
    std::array<Eigen::Isometry3f, lidar::NUM_COLUMNS> start_from_column;

    for (size_t column = 0; column < lidar::NUM_COLUMNS; column++)
    {
        const double since_s = lidar::beamTimeS(column);
        const auto orientation = this->orientations.at(
            scan.stamp_ns + static_cast<int64_t>(since_s * 1e9));
        Isometry3d motion{Eigen::Translation3d{this->velocity * since_s}};

        if (at_stamp && orientation)
        {
            motion.rotate(at_stamp->conjugate() * *orientation);
        }

        start_from_column[column] = motion.cast<float>();
    }

    const Eigen::Isometry3f base_from_lidar =
        this->base_from_lidar.cast<float>();
    Points points;

    for (size_t beam = 0; beam < lidar::NUM_BEAMS; beam++)
    {
        const Eigen::Vector3f point =
            base_from_lidar * lidar::pointOf(scan, beam);
        if (scan.isSolid(beam) && !this->own_body.contains(point))
        {
            points.push_back(
                start_from_column[beam % lidar::NUM_COLUMNS] * point);
        }
    }

    return points;
}

/* The heading is taken for 0: the IMU counts it from anywhere. */
Isometry3d Odometry::levelPose(int64_t stamp_ns) const
{
    Isometry3d pose = Isometry3d::Identity();

    if (const auto orientation = this->orientations.at(stamp_ns))
    {
        const Vector3d ahead = *orientation * Vector3d::UnitX();
        pose.rotate(
            Eigen::AngleAxisd{
                -std::atan2(ahead.y(), ahead.x()),
                Vector3d::UnitZ()});
        pose.rotate(*orientation);
    }

    return pose;
}

Isometry3d Odometry::findPose(const Surfaces& seen, int64_t stamp_ns)
{
    const double step_s = static_cast<double>(stamp_ns - this->stamp_ns) * 1e-9;
    const auto before = this->orientations.at(this->stamp_ns);
    const auto now = this->orientations.at(stamp_ns);
    Isometry3d guess = this->pose;
    guess.translate(this->velocity * step_s);

    if (before && now)
    {
        guess.rotate(before->conjugate() * *now);
    }

    this->chooseMap(guess.translation());

    const MatchLimits limits{
        .max_distance_m = this->params.max_match_distance_m,
        .robust_distance_m = this->params.robust_distance_m};
    return registerScan(
               seen,
               this->map->surfaces,
               this->map->tree,
               guess,
               limits)
        .map_from_scan;
}

void Odometry::moveTo(const Isometry3d& pose, int64_t stamp_ns)
{
    // Two poses 50 ms apart tell a speed to 5 cm/s
    constexpr double NEWEST_SHARE = 0.3;

    const double step_s = static_cast<double>(stamp_ns - this->stamp_ns) * 1e-9;
    const Vector3d step = pose.linear().transpose() *
                          (pose.translation() - this->pose.translation());

    this->velocity += NEWEST_SHARE * (step / step_s - this->velocity);
    this->pose = pose;
}

void Odometry::chooseMap(const Vector3d& place)
{
    std::vector<size_t> closest(this->keyframes.size());
    std::iota(closest.begin(), closest.end(), size_t{0});
    std::ranges::stable_sort(
        closest,
        {},
        [&](size_t index)
        { return (this->keyframes[index].place - place).squaredNorm(); });
    closest.resize(
        std::min<size_t>(closest.size(), this->params.num_keyframes_matched));
    std::ranges::sort(closest);

    if (closest == this->matched_keyframes)
    {
        return;
    }

    Surfaces surfaces;

    for (const size_t index : closest)
    {
        surfaces.add(this->keyframes[index].surfaces);
    }

    this->map = std::make_unique<Target>(std::move(surfaces));
    this->matched_keyframes = std::move(closest);
}

bool Odometry::isNewView() const
{
    constexpr int ENOUGH_AT_A_PLACE = 8;
    const double near_m = this->params.keyframe_distance_m;
    double closest_m = std::numeric_limits<double>::infinity();
    int num_around = 0;

    for (const Keyframe& keyframe : this->keyframes)
    {
        const double distance_m =
            (keyframe.place - this->pose.translation()).norm();
        closest_m = std::min(closest_m, distance_m);
        num_around += distance_m < 1.5 * near_m;
    }

    const Eigen::AngleAxisd turn{
        this->last_keyframe_turn.transpose() * this->pose.linear()};
    return closest_m > near_m ||
           (turn.angle() > this->params.keyframe_turn_deg * PI / 180. &&
            num_around < ENOUGH_AT_A_PLACE);
}

void Odometry::addKeyframe(const Surfaces& scan)
{
    const Eigen::Isometry3f pose = this->pose.cast<float>();
    Points points;
    for (const Eigen::Vector3f& point : scan.points)
    {
        points.push_back(pose * point);
    }

    Target keyframe{
        thinOut(points, static_cast<float>(this->params.map_cell_m))};
    this->keyframes.push_back(
        {this->pose.translation(), std::move(keyframe.surfaces)});
    this->last_keyframe_turn = this->pose.linear();
}

}  // namespace lance::perception
