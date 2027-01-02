// Cardinal Space Mining Club, LANCE 2027. MIT license.

// The terrain grid is a PLACEHOLDER, the lowest point of the map in each cell, so
// that every interface around it can be tried. It isn't good enough to drive by.
// What replaces it, and from where: README.md in this folder.

#include "perception/pipeline.hpp"

#include <algorithm>
#include <cmath>

#include "common/profile.hpp"


namespace lance::perception
{

void PerceptionParams::describe(ParamSet& set)
{
    set.addGroup("odometry", this->odometry);
    set.addGroup("map", this->map);
    set.add(
        "grid_resolution_m",
        this->grid_resolution_m,
        0.02,
        0.2,
        "Side of a cell of the terrain grid");
    set.add(
        "grid_size_m",
        this->grid_size_m,
        5.,
        40.,
        "Side of the terrain grid, with the start in its middle");
    set.add(
        "rock_step_m",
        this->rock_step_m,
        0.02,
        0.2,
        "Higher than its surroundings by this much is a rock");
    set.add(
        "use_rock_layer",
        this->use_rock_layer,
        "Let the trained layer add rocks that the rules miss");
}

Pipeline::Pipeline(const RobotModel& robot, const PerceptionParams& params) :
    params{params},
    odometry{robot, params.odometry},
    sparse_map{robot, params.map}
{
    this->clearGrid();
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

    if (!this->estimate.is_tracking)
    {
        this->startOverIfLost(scan.stamp_ns);
        return;
    }

    this->lost_since_ns.reset();
    this->estimate.odom_from_base = this->odometry.odomFromBase();

    {
        PROFILE_SCOPE("perception/map");
        this->sparse_map.addScan(
            this->estimate.odom_from_base,
            this->odometry.scanPoints());
    }

    PROFILE_SCOPE("perception/terrain");
    this->clearGrid();
    this->updateHeights();
    this->updateCosts();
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

void Pipeline::clearGrid()
{
    const auto side = static_cast<size_t>(
        this->params.grid_size_m / this->params.grid_resolution_m);
    this->grid.resolution_m = this->params.grid_resolution_m;
    this->grid.origin_x_m = -this->params.grid_size_m / 2.;
    this->grid.origin_y_m = -this->params.grid_size_m / 2.;
    this->grid.resize(side, side);
}

void Pipeline::updateHeights()
{
    this->sparse_map.forEach(
        [this](const Voxel& voxel)
        {
            const int64_t cell =
                this->grid.cellAt(voxel.point.x(), voxel.point.y());
            if (cell < 0)
            {
                return;
            }

            int16_t& height_mm = this->grid.height_mm[cell];
            const auto seen_mm = static_cast<int16_t>(voxel.point.z() * 1000.f);
            height_mm = height_mm == HEIGHT_UNKNOWN
                            ? seen_mm
                            : std::min(height_mm, seen_mm);
        });
}

void Pipeline::updateCosts()
{
    const auto step_mm = static_cast<int>(this->params.rock_step_m * 1000.);
    const size_t width = this->grid.width;

    for (size_t row = 1; row + 1 < this->grid.height; row++)
    {
        for (size_t column = 1; column + 1 < width; column++)
        {
            const size_t cell = row * width + column;
            const int middle = this->grid.height_mm[cell];
            if (middle == HEIGHT_UNKNOWN)
            {
                continue;
            }

            int lowest = middle;

            for (const size_t beside :
                 {cell - 1, cell + 1, cell - width, cell + width})
            {
                const int height_mm = this->grid.height_mm[beside];
                if (height_mm != HEIGHT_UNKNOWN)
                {
                    lowest = std::min(lowest, height_mm);
                }
            }

            const int step = middle - lowest;
            this->grid.kind[cell] = step > step_mm ? KIND_ROCK : 0;
            this->grid.cost[cell] = static_cast<uint8_t>(
                std::min<int>(COST_BLOCKED, step * COST_BLOCKED / step_mm));
        }
    }
}

void Pipeline::resetMap()
{
    this->sparse_map.clear();
    this->clearGrid();
}

void Pipeline::resetOdometry()
{
    this->odometry.startAgain();
    this->estimate.num_resets++;
}

}  // namespace lance::perception
