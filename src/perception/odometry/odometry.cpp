// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "perception/odometry/odometry.hpp"

#include <algorithm>
#include <array>
#include <bitset>
#include <cmath>
#include <limits>
#include <numeric>

#include "common/profile.hpp"
#include "perception/odometry/search.hpp"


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
        "keyframe_fit",
        this->keyframe_fit,
        0.,
        1.,
        "Or when less than this share of it lies on the map");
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
    max_speed_mps{robot.maxTrackSpeedMps()},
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

    std::vector<uint16_t> beams = this->usableBeams(scan);
    if (beams.size() < LEAST_POINTS)
    {
        return false;
    }

    Points points = this->pointsAtStamp(scan, beams);
    const Target seen{
        thinOut(points, static_cast<float>(this->params.scan_cell_m))};

    if (this->keyframes.empty())
    {
        this->pose = this->levelPose(scan.stamp_ns);
    }
    else
    {
        const auto pose = this->findPose(seen.surfaces, scan.stamp_ns);
        if (!pose)
        {
            return false;
        }

        this->moveTo(*pose, scan.stamp_ns);
    }

    if (this->isNewView())
    {
        this->addKeyframe(seen.surfaces);
    }

    this->stamp_ns = scan.stamp_ns;
    this->orientation = this->orientations.at(scan.stamp_ns);
    this->points = std::move(points);
    this->beams = std::move(beams);
    return true;
}

void Odometry::startAgain()
{
    this->stamp_ns = 0;
    this->velocity.setZero();
    this->keyframes.clear();
    this->matched_keyframes.clear();
}

/* Those that came back from something, and not from the robot itself. */
std::vector<uint16_t> Odometry::usableBeams(const lidar::Scan& scan) const
{
    const Eigen::Isometry3f base_from_lidar =
        this->base_from_lidar.cast<float>();
    std::vector<uint16_t> beams;

    for (size_t beam = 0; beam < lidar::NUM_BEAMS; beam++)
    {
        if (scan.isSolid(beam) &&
            !this->own_body.contains(
                base_from_lidar * lidar::pointOf(scan, beam)))
        {
            beams.push_back(static_cast<uint16_t>(beam));
        }
    }

    return beams;
}

/* A turn of the sensor takes 50 ms, in which the robot turns by up to 4 degrees
 * and drives 2 cm. This puts every point where it was seen from at the start. */
Points Odometry::pointsAtStamp(
    const lidar::Scan& scan,
    const std::vector<uint16_t>& beams) const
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

    for (const uint16_t beam : beams)
    {
        points.push_back(
            start_from_column[beam % lidar::NUM_COLUMNS] *
            (base_from_lidar * lidar::pointOf(scan, beam)));
    }

    return points;
}

/* Where it was last, turned since and level as the IMU says. */
Isometry3d Odometry::levelPose(int64_t stamp_ns) const
{
    const auto now = this->orientations.at(stamp_ns);
    if (!now)
    {
        return this->pose;
    }

    const Eigen::Quaterniond turn =
        this->orientation.value_or(*now).conjugate() * *now;
    const Eigen::Matrix3d facing =
        this->pose.linear() * turn.toRotationMatrix();
    const Eigen::Matrix3d by_imu = now->toRotationMatrix();
    const auto headingOf = [](const Eigen::Matrix3d& axes)
    { return std::atan2(axes(1, 0), axes(0, 0)); };

    Isometry3d pose{Eigen::Translation3d{this->pose.translation()}};
    pose.rotate(
        Eigen::AngleAxisd{
            headingOf(facing) - headingOf(by_imu),
            Vector3d::UnitZ()});
    pose.rotate(by_imu);
    return pose;
}

std::optional<Isometry3d> Odometry::findPose(
    const Surfaces& seen,
    int64_t stamp_ns)
{
    constexpr double SPEED_HOLDS_S = 0.3;
    // A LiDAR that was switched off counts its heading anew. How long it takes
    // to start isn't measured yet (#36)
    constexpr double HEADING_HOLDS_S = 15.;
    // At KSC it was never below 0.42, and mostly around 0.7
    constexpr double LEAST_FIT = 0.4;

    const double since_s =
        static_cast<double>(stamp_ns - this->stamp_ns) * 1e-9;
    const auto now = this->orientations.at(stamp_ns);
    Isometry3d guess = this->pose;

    if (this->orientation && now)
    {
        guess.rotate(this->orientation->conjugate() * *now);
    }

    if (since_s < SPEED_HOLDS_S)
    {
        guess.translation() += this->pose.linear() * this->velocity * since_s;
        this->chooseMap(
            guess.translation(),
            this->params.num_keyframes_matched);
        const Registration found = registerScan(
            seen,
            this->map->surfaces,
            this->map->tree,
            guess,
            this->matchLimits());

        this->fit = found.fit;
        if (found.fit > LEAST_FIT)
        {
            return found.map_from_scan;
        }
    }

    const bool has_lost_heading = this->orientation && !now;
    if (has_lost_heading || since_s > HEADING_HOLDS_S)
    {
        return std::nullopt;
    }

    return this->lookAround(seen, guess, this->max_speed_mps * since_s);
}

/* For after a gap, or when a scan doesn't fit where it should. */
std::optional<Isometry3d> Odometry::lookAround(
    const Surfaces& seen,
    const Isometry3d& guess,
    double max_way_m)
{
    // Right places had 0.64 and more after 66 gaps cut into KSC's recordings,
    // wrong ones up to 0.42
    constexpr double LEAST_FIT = 0.5;
    constexpr double NEAR_M = 0.3;
    constexpr double FAR_M = 3.;

    this->chooseMap(guess.translation(), this->keyframes.size());
    const Registration found = searchPose(
        seen,
        this->map->surfaces,
        this->map->tree,
        guess,
        std::min(max_way_m + NEAR_M, FAR_M),
        this->matchLimits());
    this->fit = found.fit;
    return found.fit > LEAST_FIT ? std::optional{found.map_from_scan}
                                 : std::nullopt;
}

MatchLimits Odometry::matchLimits() const
{
    return {
        .max_distance_m = this->params.max_match_distance_m,
        .robust_distance_m = this->params.robust_distance_m};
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

void Odometry::chooseMap(const Vector3d& place, size_t num_keyframes)
{
    std::vector<size_t> closest(this->keyframes.size());
    std::iota(closest.begin(), closest.end(), size_t{0});
    std::ranges::stable_sort(
        closest,
        {},
        [&](size_t index)
        { return (this->keyframes[index].place - place).squaredNorm(); });
    closest.resize(std::min(closest.size(), num_keyframes));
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
    double closest_m = std::numeric_limits<double>::infinity();

    for (const Keyframe& keyframe : this->keyframes)
    {
        closest_m = std::min(
            closest_m,
            (keyframe.place - this->pose.translation()).norm());
    }

    return closest_m > this->params.keyframe_distance_m ||
           this->fit < this->params.keyframe_fit;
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
}

}  // namespace lance::perception
