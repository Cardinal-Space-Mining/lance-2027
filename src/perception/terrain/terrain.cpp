// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "perception/terrain/terrain.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include "perception/terrain/ground_level.hpp"
#include "perception/terrain/hollows.hpp"


namespace lance::perception
{

namespace
{

constexpr double LEVEL_REACH_M = 0.45;
constexpr double LEVEL_AREA_M2 = 0.05;  // less seen around a cell says nothing

constexpr double ROBOT_HEIGHT_M = 0.9;
constexpr int MIN_HITS = 2;

// Ruts and clods are smaller than rocks, but what stands tall is no clod: from
// afar only its near face shows
constexpr double ROCK_AREA_M2 = 0.02;
constexpr double TALL_ROCK_AREA_M2 = 0.01;
constexpr int16_t TALL_MM = 90;
constexpr int16_t FOOT_MM = 20;
constexpr double FOOT_M = 0.15;

constexpr double CRATER_AREA_M2 = 0.02;
constexpr double CRATER_REACH_M = 0.6;
constexpr int16_t RIM_MM = 20;
constexpr double RIM_M = 0.2;

constexpr double SLOPE_REACH_M = 0.2;

constexpr int COST_STEP = 150;  // as high as a rock, but too small for one

int16_t toMm(double height_m)
{
    return static_cast<int16_t>(std::lround(height_m * 1000.));
}

}  // namespace


void TerrainParams::describe(ParamSet& set)
{
    set.add("resolution_m", this->resolution_m, 0.02, 0.2, "Side of a cell");
    set.add(
        "size_m",
        this->size_m,
        5.,
        40.,
        "Side of the grid, with the start in its middle");
    set.add(
        "rock_step_m",
        this->rock_step_m,
        0.02,
        0.2,
        "Higher than the ground around it by this much is a rock");
    set.add(
        "own_rock_step_m",
        this->own_rock_step_m,
        0.02,
        0.3,
        "The same where the robot has driven");
    set.add(
        "crater_depth_m",
        this->crater_depth_m,
        0.01,
        0.2,
        "Lower than all sides by this much is a crater");
    set.add(
        "steepest_deg",
        this->steepest_deg,
        5.,
        45.,
        "Steeper ground is blocked");
}

Terrain::Terrain(const RobotModel& robot, const TerrainParams& params) :
    robot{robot},
    params{params},
    rock_step_mm{toMm(params.rock_step_m)},
    own_rock_step_mm{toMm(params.own_rock_step_m)}
{
    this->terrain.resolution_m = params.resolution_m;
    this->terrain.origin_x_m = -params.size_m / 2.;
    this->terrain.origin_y_m = -params.size_m / 2.;
    this->startAgain();
}

void Terrain::startAgain()
{
    this->clear();
    this->is_own = Marks{this->terrain.width, this->terrain.cost.size()};
}

void Terrain::clear()
{
    const auto side = static_cast<size_t>(this->toCells(this->params.size_m));
    this->terrain.resize(side, side);
    this->natural_kind.assign(side * side, 0);
}

void Terrain::addPose(const Pose2& pose)
{
    const double step_m = this->params.resolution_m / 2.;

    for (const OutlineSection& part : this->robot.outline)
    {
        for (double x_m = part.rear_x_m; x_m <= part.front_x_m; x_m += step_m)
        {
            for (double y_m = -part.half_width_m; y_m <= part.half_width_m;
                 y_m += step_m)
            {
                const Pose2 place = compose(pose, {x_m, y_m, 0.});
                const int64_t cell = this->terrain.cellAt(place.x_m, place.y_m);
                if (cell >= 0)
                {
                    this->is_own[cell] = true;
                }
            }
        }
    }
}

void Terrain::update(const SparseMap& map, int64_t stamp_ns)
{
    this->terrain.stamp_ns = stamp_ns;

    this->measureHeights(map);
    this->level_mm = findGroundLevel(
        this->terrain.height_mm,
        this->terrain.width,
        this->toCells(LEVEL_REACH_M),
        this->toNumCells(LEVEL_AREA_M2));
    this->measureRises(map);

    this->markSteps();
    this->findRocks();
    this->findCraters();
    this->findSteepGround();

    this->setCosts();
    this->rememberNaturalKinds();
}

void Terrain::measureHeights(const SparseMap& map)
{
    std::ranges::fill(this->terrain.height_mm, HEIGHT_UNKNOWN);
    this->most_hits.assign(this->terrain.height_mm.size(), 0);

    map.forEach(
        [this](const Voxel& voxel)
        {
            const int64_t cell = this->innerCellAt(voxel.point);
            if (cell >= 0 && voxel.num_hits > this->most_hits[cell])
            {
                this->most_hits[cell] = voxel.num_hits;
                this->terrain.height_mm[cell] = toMm(voxel.point.z());
            }
        });

    std::ranges::transform(
        this->most_hits,
        this->terrain.num_hits.begin(),
        [](uint16_t hits) { return std::min<uint16_t>(hits, 255); });
}

/* What hangs so high that the robot fits under it doesn't count. */
void Terrain::measureRises(const SparseMap& map)
{
    this->rise_mm.assign(this->terrain.height_mm.size(), 0);

    map.forEach(
        [this](const Voxel& voxel)
        {
            const int64_t cell = this->innerCellAt(voxel.point);
            if (cell < 0 || voxel.num_hits < MIN_HITS ||
                this->level_mm[cell] == HEIGHT_UNKNOWN)
            {
                return;
            }

            const int rise_mm = toMm(voxel.point.z()) - this->level_mm[cell];
            if (rise_mm > this->rise_mm[cell] &&
                rise_mm < ROBOT_HEIGHT_M * 1000.)
            {
                this->rise_mm[cell] = static_cast<int16_t>(rise_mm);
            }
        });
}

void Terrain::markSteps()
{
    for (size_t cell = 0; cell < this->terrain.kind.size(); cell++)
    {
        uint8_t kind = this->is_own[cell] ? KIND_OWN : 0;

        if (this->rise_mm[cell] > this->rock_step_mm)
        {
            kind |= KIND_STEP_UP;
        }
        else if (
            this->level_mm[cell] - this->terrain.height_mm[cell] >
                this->rock_step_mm &&
            this->terrain.height_mm[cell] != HEIGHT_UNKNOWN)
        {
            kind |= KIND_STEP_DOWN;
        }

        this->terrain.kind[cell] = kind;
    }
}

void Terrain::findRocks()
{
    Marks high{this->terrain.width, this->rise_mm.size()};
    Marks foot = high;

    for (size_t cell = 0; cell < this->rise_mm.size(); cell++)
    {
        const bool is_disturbed = this->isDisturbed(cell, KIND_ROCK);
        high[cell] =
            this->rise_mm[cell] >
            (is_disturbed ? this->own_rock_step_mm : this->rock_step_mm);
        foot[cell] = this->rise_mm[cell] > FOOT_MM && !is_disturbed;
    }

    for (Cells& patch : findPatches(high))
    {
        if (this->isRock(patch))
        {
            growPatch(patch, foot, this->toCells(FOOT_M));
            this->markPatch(patch, KIND_ROCK);
        }
    }
}

bool Terrain::isRock(const Cells& patch) const
{
    const auto num_tall = std::ranges::count_if(
        patch,
        [this](uint32_t cell) { return this->rise_mm[cell] > TALL_MM; });

    return std::ssize(patch) >= this->toNumCells(ROCK_AREA_M2) ||
           num_tall >= this->toNumCells(TALL_ROCK_AREA_M2);
}

void Terrain::findCraters()
{
    const std::vector<int16_t> depth_mm = findHollowDepth(
        this->groundWithoutRocks(),
        this->terrain.width,
        this->toCells(CRATER_REACH_M));
    const int16_t least_mm = toMm(this->params.crater_depth_m);
    Marks deep{this->terrain.width, depth_mm.size()};
    Marks rim = deep;

    for (size_t cell = 0; cell < depth_mm.size(); cell++)
    {
        const bool is_disturbed = this->isDisturbed(cell, KIND_CRATER);
        deep[cell] = depth_mm[cell] > least_mm && !is_disturbed;
        rim[cell] = depth_mm[cell] > RIM_MM && !is_disturbed;
    }

    for (Cells& patch : findPatches(deep))
    {
        if (std::ssize(patch) >= this->toNumCells(CRATER_AREA_M2))
        {
            growPatch(patch, rim, this->toCells(RIM_M));
            this->markPatch(patch, KIND_CRATER);
        }
    }
}

std::vector<int16_t> Terrain::groundWithoutRocks() const
{
    std::vector<int16_t> ground_mm = this->terrain.height_mm;

    for (size_t cell = 0; cell < ground_mm.size(); cell++)
    {
        const int16_t level = this->level_mm[cell];
        if (level == HEIGHT_UNKNOWN)
        {
            continue;
        }

        const bool is_rock = this->terrain.kind[cell] & KIND_ROCK;
        ground_mm[cell] = is_rock ? level : std::min(ground_mm[cell], level);
    }

    return ground_mm;
}

void Terrain::findSteepGround()
{
    const std::vector<int16_t> ground_mm =
        smoothHeights(this->terrain.height_mm, this->terrain.width);
    const auto across = static_cast<size_t>(this->toCells(SLOPE_REACH_M));
    const size_t down = across * this->terrain.width;
    const double length_mm =
        2000. * static_cast<double>(across) * this->params.resolution_m;
    const double most_mm =
        length_mm * std::tan(this->params.steepest_deg * PI / 180.);

    for (size_t cell = down; cell + down < ground_mm.size(); cell++)
    {
        const std::array<int16_t, 4> sides_mm{
            ground_mm[cell - across],
            ground_mm[cell + across],
            ground_mm[cell - down],
            ground_mm[cell + down]};
        if (std::ranges::count(sides_mm, HEIGHT_UNKNOWN) > 0 ||
            this->terrain.kind[cell] & (KIND_ROCK | KIND_CRATER))
        {
            continue;
        }

        const double rise_mm =
            std::hypot(sides_mm[1] - sides_mm[0], sides_mm[3] - sides_mm[2]);

        if (rise_mm > most_mm)
        {
            this->terrain.kind[cell] |= KIND_STEEP;
        }
    }
}

void Terrain::setCosts()
{
    for (size_t cell = 0; cell < this->terrain.cost.size(); cell++)
    {
        const int16_t height_mm = this->terrain.height_mm[cell];
        const int16_t level = this->level_mm[cell];
        uint8_t& cost = this->terrain.cost[cell];

        if (height_mm == HEIGHT_UNKNOWN || level == HEIGHT_UNKNOWN)
        {
            cost = COST_UNKNOWN;
        }
        else if (
            this->terrain.kind[cell] & (KIND_ROCK | KIND_CRATER | KIND_STEEP))
        {
            cost = COST_BLOCKED;
        }
        else
        {
            const int step_mm =
                std::max<int>(this->rise_mm[cell], level - height_mm);
            cost = static_cast<uint8_t>(
                std::min(COST_STEP, COST_STEP * step_mm / this->rock_step_mm));
        }
    }
}

void Terrain::rememberNaturalKinds()
{
    for (size_t cell = 0; cell < this->natural_kind.size(); cell++)
    {
        if (!this->is_own[cell])
        {
            this->natural_kind[cell] = this->terrain.kind[cell];
        }
    }
}

void Terrain::markPatch(const Cells& patch, uint8_t kind)
{
    for (const uint32_t cell : patch)
    {
        this->terrain.kind[cell] |= kind;
    }
}

bool Terrain::isDisturbed(size_t cell, uint8_t kind) const
{
    return this->is_own[cell] && !(this->natural_kind[cell] & kind);
}

int64_t Terrain::innerCellAt(const Eigen::Vector3f& point) const
{
    const double reach_m = this->params.size_m / 2. - this->params.resolution_m;
    const bool is_inside =
        std::abs(point.x()) < reach_m && std::abs(point.y()) < reach_m;
    return is_inside ? this->terrain.cellAt(point.x(), point.y()) : -1;
}

int Terrain::toCells(double length_m) const
{
    return static_cast<int>(std::lround(length_m / this->params.resolution_m));
}

int Terrain::toNumCells(double area_m2) const
{
    const double cell_m2 =
        this->params.resolution_m * this->params.resolution_m;
    return static_cast<int>(std::lround(area_m2 / cell_m2));
}

}  // namespace lance::perception
