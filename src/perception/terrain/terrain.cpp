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

// --- The ground level ---
// The median over a square that goes so far to every side of a cell: wide enough
// for a rock of 0.5 m to be less than half of it
constexpr double LEVEL_REACH_M = 0.45;
// With less than this known in the square, the cell has no level
constexpr double LEVEL_AREA_M2 = 0.05;

// --- Obstacles ---
// What hangs higher than this over the ground, the robot passes under
constexpr int ROBOT_HEIGHT_MM = 900;
// A point of the map that was hit less often may be a stray one
constexpr int MIN_HITS = 2;

// Seen from above, smaller patches than this are ruts and clods. But what stands
// taller than TALL_MM is no clod: from afar only a rock's near face shows
constexpr double ROCK_AREA_M2 = 0.02;
constexpr double TALL_ROCK_AREA_M2 = 0.01;
constexpr int16_t TALL_MM = 90;
// A rock's foot: cells around it that are this much above the level, up to this
// far away
constexpr int16_t FOOT_MM = 20;
constexpr double FOOT_M = 0.15;

// The same for craters: the smallest there is, from how far away its sides are
// looked for, and the rim that belongs to it
constexpr double CRATER_AREA_M2 = 0.02;
constexpr double CRATER_REACH_M = 0.6;
constexpr int16_t RIM_MM = 20;
constexpr double RIM_M = 0.2;

// A slope is the difference between so far on one side and on the other: shorter
// than the robot, and longer than a clod
constexpr double SLOPE_REACH_M = 0.2;

// --- Costs ---
// Of a step as high as a rock that is too small to be one. 0 is flat, and 254
// blocked
constexpr int COST_STEP = 150;

int16_t toMm(double height_m)
{
    return static_cast<int16_t>(std::lround(height_m * 1000.));
}

/* Cells after the grid has moved on by so many. */
template<typename T>
std::vector<T> moved(
    const std::vector<T>& cells,
    const Eigen::Vector2i& size,
    const Eigen::Vector2i& by,
    T in_new_ones)
{
    std::vector<T> result(cells.size(), in_new_ones);
    if ((by.array().abs() >= size.array()).any())
    {
        return result;
    }

    const Eigen::Vector2i from = (-by).cwiseMax(0);
    const Eigen::Vector2i to = size - by.cwiseMax(0);

    for (int row = from.y(); row < to.y(); row++)
    {
        const auto source = cells.begin() + (row + by.y()) * size.x() + by.x();
        std::copy(
            source + from.x(),
            source + to.x(),
            result.begin() + row * size.x() + from.x());
    }

    return result;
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
        "Side of the grid, which follows the robot");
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
    this->startAgain();
}

void Terrain::startAgain()
{
    this->clear();
    this->is_own = Marks{this->width(), this->terrain.numCells()};
    // The start in the middle: the robot may go any way from there
    this->terrain.origin_m.setConstant(-this->params.size_m / 2.);
}

void Terrain::clear()
{
    this->terrain.resize(
        Eigen::Vector2i::Constant(this->toCells(this->params.size_m)));
    this->natural_kind.assign(this->terrain.numCells(), 0);
}

void Terrain::addPose(const Eigen::Isometry3d& map_from_base)
{
    const double step_m = this->params.resolution_m / 2.;
    const Pose2 pose = toPose2(map_from_base);
    this->robot_at = map_from_base.translation();
    this->followRobot();

    for (const OutlineSection& part : this->robot.outline)
    {
        for (double x_m = part.rear_x_m; x_m <= part.front_x_m; x_m += step_m)
        {
            for (double y_m = -part.half_width_m; y_m <= part.half_width_m;
                 y_m += step_m)
            {
                const Pose2 place = compose(pose, {x_m, y_m, 0.});
                const int64_t cell =
                    this->terrain.cellAt({place.x_m, place.y_m});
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

    this->look(map);
    this->followGround();
    this->measureHeights();
    this->level_mm = findGroundLevel(
        this->terrain.height_mm,
        this->width(),
        toMm(this->robot_at.z()),
        this->toCells(LEVEL_REACH_M),
        this->toNumCells(LEVEL_AREA_M2));
    this->measureRises();

    this->markSteps();
    this->findRocks();
    this->findCraters();
    this->findSteepGround();

    this->setCosts();
    this->rememberNaturalKinds();
}

/* Moves the grid, with what is in it, when the robot has come halfway to its
 * edge. */
void Terrain::followRobot()
{
    TerrainGrid& grid = this->terrain;
    const Eigen::Vector2i middle = grid.size / 2;
    const Eigen::Vector2i robot_cell =
        ((this->robot_at.head<2>() - grid.origin_m) / grid.resolution_m)
            .array()
            .round()
            .cast<int>();
    const Eigen::Vector2i by = robot_cell - middle;

    if (by.cwiseAbs().maxCoeff() < middle.x() / 2)
    {
        return;
    }

    const auto move = [&](auto& cells, auto in_new_ones)
    { cells = moved(cells, grid.size, by, in_new_ones); };
    move(grid.height_mm, HEIGHT_UNKNOWN);
    move(grid.num_hits, uint8_t{0});
    move(grid.cost, COST_UNKNOWN);
    move(grid.kind, uint8_t{0});
    move(this->is_own.is_marked, uint8_t{0});
    move(this->natural_kind, uint8_t{0});
    grid.origin_m += by.cast<double>() * grid.resolution_m;
}

/* Without the outermost cells, so that every one has eight around it. */
void Terrain::look(const SparseMap& map)
{
    constexpr double FAR_M = 30.;  // up and down, where int16_t ends in mm

    const Eigen::Vector2d margin =
        Eigen::Vector2d::Constant(this->terrain.resolution_m);
    const Eigen::Vector2d corner = this->terrain.origin_m + margin;
    const Eigen::Vector2d far_corner =
        this->terrain.origin_m - margin +
        this->terrain.size.cast<double>() * this->terrain.resolution_m;
    const Eigen::AlignedBox3f box{
        Eigen::Vector3d{    corner.x(),     corner.y(), -FAR_M}
        .cast<float>(),
        Eigen::Vector3d{far_corner.x(), far_corner.y(),  FAR_M}
        .cast<float>()
    };

    this->sightings.clear();

    map.forEachIn(
        box,
        [&](const Voxel& voxel)
        {
            if (box.contains(voxel.point))
            {
                const int64_t cell =
                    this->terrain.cellAt(voxel.point.head<2>().cast<double>());
                this->sightings.push_back(
                    {static_cast<uint32_t>(cell),
                     toMm(voxel.point.z()),
                     voxel.num_hits});
            }
        });
}

/* From the robot outwards, cell by cell: the lowest that was seen is ground if the
 * step to it isn't as high as the robot. Under a ceiling, and where nothing was
 * seen, the ground is taken to go on level. So a hill may be of any height. */
void Terrain::followGround()
{
    std::vector<int16_t> lowest_mm(this->terrain.numCells(), HEIGHT_UNKNOWN);

    for (const auto& [cell, height_mm, num_hits] : this->sightings)
    {
        if (num_hits >= MIN_HITS &&
            (lowest_mm[cell] == HEIGHT_UNKNOWN || height_mm < lowest_mm[cell]))
        {
            lowest_mm[cell] = height_mm;
        }
    }

    this->ground_mm.assign(this->terrain.numCells(), HEIGHT_UNKNOWN);
    const int64_t start = this->terrain.cellAt(this->robot_at.head<2>());
    Cells reached{static_cast<uint32_t>(start)};
    this->ground_mm[start] = toMm(this->robot_at.z());

    for (size_t i = 0; i < reached.size(); i++)
    {
        const uint32_t from = reached[i];
        if (this->isOutermost(from))
        {
            continue;
        }

        for (const uint32_t cell : cellsAround(from, this->width()))
        {
            if (this->ground_mm[cell] != HEIGHT_UNKNOWN)
            {
                continue;
            }

            const int16_t before_mm = this->ground_mm[from];
            const bool is_ground =
                lowest_mm[cell] != HEIGHT_UNKNOWN &&
                std::abs(lowest_mm[cell] - before_mm) < ROBOT_HEIGHT_MM;
            this->ground_mm[cell] = is_ground ? lowest_mm[cell] : before_mm;
            reached.push_back(cell);
        }
    }
}

void Terrain::measureHeights()
{
    std::ranges::fill(this->terrain.height_mm, HEIGHT_UNKNOWN);
    this->most_hits.assign(this->terrain.numCells(), 0);

    for (const auto& [cell, height_mm, num_hits] : this->sightings)
    {
        if (num_hits > this->most_hits[cell] &&
            height_mm < this->ground_mm[cell] + ROBOT_HEIGHT_MM)
        {
            this->most_hits[cell] = num_hits;
            this->terrain.height_mm[cell] = height_mm;
        }
    }

    std::ranges::transform(
        this->most_hits,
        this->terrain.num_hits.begin(),
        [](uint16_t hits) { return std::min<uint16_t>(hits, 255); });
}

/* What hangs so high that the robot fits under it doesn't count. */
void Terrain::measureRises()
{
    this->rise_mm.assign(this->terrain.numCells(), 0);

    for (const auto& [cell, height_mm, num_hits] : this->sightings)
    {
        if (num_hits < MIN_HITS || this->level_mm[cell] == HEIGHT_UNKNOWN)
        {
            continue;
        }

        const int rise_mm = height_mm - this->level_mm[cell];
        if (rise_mm > this->rise_mm[cell] && rise_mm < ROBOT_HEIGHT_MM)
        {
            this->rise_mm[cell] = static_cast<int16_t>(rise_mm);
        }
    }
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
    Marks high{this->width(), this->rise_mm.size()};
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
        this->width(),
        this->toCells(CRATER_REACH_M));
    const int16_t least_mm = toMm(this->params.crater_depth_m);
    Marks deep{this->width(), depth_mm.size()};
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
        smoothHeights(this->terrain.height_mm, this->width());
    const auto across = static_cast<size_t>(this->toCells(SLOPE_REACH_M));
    const size_t down = across * this->width();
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

bool Terrain::isOutermost(uint32_t cell) const
{
    const uint32_t column = cell % this->width();
    const uint32_t row = cell / this->width();
    return column == 0 || row == 0 || column + 1 == this->width() ||
           row + 1 == static_cast<uint32_t>(this->terrain.size.y());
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
