// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "perception/pipeline.hpp"

#include <algorithm>
#include <cmath>

#include "common/geometry.hpp"
#include "common/log.hpp"
#include "common/profile.hpp"


namespace lance::perception
{

void PerceptionParams::describe(ParamSet& set)
{
    set.addGroup("odometry", this->odometry);
    set.addGroup("alignment", this->alignment);
    set.addGroup("map", this->map);
    set.addGroup("terrain", this->terrain);
    set.add(
        "use_rock_layer",
        this->use_rock_layer,
        "Let the trained layer add rocks that the rules miss");
}

Pipeline::Pipeline(const RobotModel& robot, const PerceptionParams& params) :
    params{params},
    odometry{robot, params.odometry},
    alignment{params.alignment},
    sparse_map{robot, params.map},
    ground{robot, params.terrain}
{
}

void Pipeline::addImu(const lidar::ImuSample& sample)
{
    this->odometry.addImu(sample);
}

void Pipeline::addScan(const lidar::Scan& scan)
{
    PROFILE_SCOPE("perception/scan");

    this->estimate.stamp_ns = scan.stamp_ns;
    this->estimate.is_tracking = this->odometry.addScan(scan);

    if (this->odometry.isBlind())
    {
        this->lost_since_ns.reset();  // it finds its place when it sees again
        return;
    }
    if (!this->estimate.is_tracking)
    {
        this->startOverIfLost(scan.stamp_ns);
        return;
    }

    this->lost_since_ns.reset();
    this->estimate.odom_from_base = this->odometry.odomFromBase();
    this->align(scan);
    this->lookForReflectors(scan);
    this->updateMap();
    this->updateTerrain();
}

/* After a gap it finds its place with the first scan or not at all: then the
 * longer it tries, the sooner something wrong fits by chance. */
void Pipeline::startOverIfLost(int64_t stamp_ns)
{
    constexpr int64_t PATIENCE_NS = 3'000'000'000;

    if (stamp_ns - this->lost_since_ns.value_or(stamp_ns) < PATIENCE_NS)
    {
        this->lost_since_ns = this->lost_since_ns.value_or(stamp_ns);
        return;
    }

    this->lost_since_ns.reset();
    this->resetMap();
    this->resetOdometry();
}

void Pipeline::align(const lidar::Scan& scan)
{
    PROFILE_SCOPE("perception/alignment");

    const std::vector<uint16_t>& beams = this->odometry.scanBeams();
    Points reflections;

    for (size_t i = 0; i < beams.size(); i++)
    {
        const double range_m = scan.range_mm[beams[i]] * 1e-3;
        if (scan.flags[beams[i]] & lidar::FLAG_REFLECTOR &&
            range_m < this->params.alignment.max_range_m)
        {
            reflections.push_back(this->odometry.scanPoints()[i]);
        }
    }

    this->alignment.addScan(reflections, this->estimate.odom_from_base);

    const auto& found = this->alignment.mapFromOdom();
    if (!found)
    {
        return;
    }

    if (!this->estimate.is_aligned)
    {
        const Pose2 place = toPose2(*found * this->estimate.odom_from_base);
        LOG_INFO(
            "perception",
            "found the boards: {:.2f} and {:.2f} m from the corner",
            place.x_m,
            place.y_m);
    }

    this->estimate.map_from_odom = *found;
    this->estimate.is_aligned = true;
}

void Pipeline::lookForReflectors(const lidar::Scan& scan)
{
    // Other things shine too: at KSC a few returns in every scan
    constexpr size_t LEAST_RETURNS = 60;
    constexpr double FARTHEST_M = 4.;

    const std::vector<uint16_t>& beams = this->odometry.scanBeams();
    std::vector<float> x_m;
    std::vector<float> y_m;

    for (size_t i = 0; i < beams.size(); i++)
    {
        if (scan.flags[beams[i]] & lidar::FLAG_REFLECTOR &&
            scan.range_mm[beams[i]] < FARTHEST_M * 1e3)
        {
            x_m.push_back(this->odometry.scanPoints()[i].x());
            y_m.push_back(this->odometry.scanPoints()[i].y());
        }
    }

    this->estimate.reflectors.reset();

    if (x_m.size() < LEAST_RETURNS)
    {
        return;
    }

    const auto medianOf = [](std::vector<float>& values)
    {
        const auto middle =
            values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
        std::nth_element(values.begin(), middle, values.end());
        return static_cast<double>(*middle);
    };
    this->estimate.reflectors = {medianOf(x_m), medianOf(y_m)};
}

void Pipeline::updateMap()
{
    PROFILE_SCOPE("perception/map");

    this->sparse_map.addScan(
        this->estimate.odom_from_base,
        this->odometry.scanPoints());
}

void Pipeline::updateTerrain()
{
    constexpr uint32_t SCANS_PER_GRID = 5;  // 4 Hz

    this->ground.addPose(this->estimate.odom_from_base);

    if (this->num_scans++ % SCANS_PER_GRID == 0)
    {
        PROFILE_SCOPE("perception/terrain");
        this->ground.update(this->sparse_map, this->estimate.stamp_ns);
    }
}

void Pipeline::resetMap()
{
    this->sparse_map.clear();
    this->ground.clear();
}

void Pipeline::resetOdometry()
{
    this->odometry.startAgain();
    this->ground.startAgain();
    this->estimate.num_resets++;
    this->resetAlignment();
}

void Pipeline::resetAlignment()
{
    this->alignment.startAgain();
    this->estimate.is_aligned = false;
}

}  // namespace lance::perception
