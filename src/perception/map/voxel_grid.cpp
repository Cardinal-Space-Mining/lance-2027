// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "perception/map/voxel_grid.hpp"

#include <algorithm>
#include <bit>
#include <ranges>

#include <Eigen/Eigenvalues>


namespace lance::perception
{

using Eigen::Vector3f;
using Eigen::Vector3i;

namespace
{

constexpr int SURFACE_REACH = 2;
// Squared. Less than to the corners
constexpr int MOST_NEIGHBOUR_DISTANCE = 6;


/* The block of a cell, or the region of a block. */
Vector3i blockAt(const Vector3i& cell)
{
    return {cell.x() >> 3, cell.y() >> 3, cell.z() >> 3};
}

int rowInBlock(const Vector3i& cell)
{
    return (cell.x() & 7) << 3 | (cell.y() & 7);
}

int indexInBlock(const Vector3i& cell)
{
    return rowInBlock(cell) << 3 | (cell.z() & 7);
}

/* A block's place in its region on the Morton curve: the bits of x, y and z in
 * turn. */
int alongCurve(const Vector3i& place)
{
    const auto spread = [](int value)
    { return (value & 4) << 4 | (value & 2) << 2 | (value & 1); };
    return spread(place.x()) << 2 | spread(place.y()) << 1 | spread(place.z());
}

int alongCurveOf(const VoxelGrid::Block* block)
{
    return alongCurve(block->place);
}

void merge(Voxel& voxel, const Vector3f& point)
{
    // The mean of the first so many, and after that new ones count for more
    constexpr float MOST_WEIGHT = 20.f;

    if (voxel.num_hits < std::numeric_limits<uint16_t>::max())
    {
        voxel.num_hits++;
    }

    voxel.num_misses = 0;
    voxel.num_doubts = 0;

    const float share =
        1.f / std::min(static_cast<float>(voxel.num_hits), MOST_WEIGHT);
    voxel.point += share * (point - voxel.point);
}

}  // namespace


VoxelGrid::VoxelGrid(float cell_m) :
    cell_m{cell_m},
    block_m{cell_m * static_cast<float>(BLOCK_SIDE)}
{
}

void VoxelGrid::clear()
{
    this->num_voxels = 0;
    this->regions.clear();
    this->region_at.clear();
    this->blocks.clear();
}

void VoxelGrid::add(const Vector3f& point)
{
    const Vector3i cell = (point / this->cell_m).array().floor().cast<int>();

    Voxel* voxel = this->findVoxel(cell);
    if (!voxel)
    {
        voxel = this->findMergeable(point, cell);
    }

    if (voxel)
    {
        merge(*voxel, point);
    }
    else
    {
        this->createVoxel(point, cell);
    }
}


// --- Blocks ------------------------------------------------------------------

size_t VoxelGrid::PlaceHash::operator()(const Vector3i& place) const
{
    constexpr uint64_t MASK = (1ull << 21) - 1;
    uint64_t hash = (static_cast<uint64_t>(place.x()) & MASK) << 42 |
                    (static_cast<uint64_t>(place.y()) & MASK) << 21 |
                    (static_cast<uint64_t>(place.z()) & MASK);
    hash ^= hash >> 31;
    hash *= 0x9E3779B97F4A7C15ull;
    return static_cast<size_t>(hash ^ (hash >> 29));
}

VoxelGrid::Blocks VoxelGrid::allBlocks() const
{
    Blocks found;
    found.reserve(this->blocks.size());

    for (const Region& region : this->regions)
    {
        found.insert(found.end(), region.blocks.begin(), region.blocks.end());
    }

    return found;
}

VoxelGrid::Blocks VoxelGrid::blocksIn(const Box& box) const
{
    // Merging moves points out of their cell, by less than a cell
    const Vector3f margin = Vector3f::Constant(this->cell_m);
    const Vector3i first =
        ((box.min() - margin) / this->block_m).array().floor().cast<int>();
    const Vector3i last =
        ((box.max() + margin) / this->block_m).array().floor().cast<int>();
    Blocks found;

    this->forEachRegion(
        blockAt(first),
        blockAt(last),
        [&](const Region& region)
        {
            std::ranges::copy_if(
                region.blocks,
                std::back_inserter(found),
                [&](const Block* block)
                {
                    return (block->place.array() >= first.array()).all() &&
                           (block->place.array() <= last.array()).all();
                });
        });

    return found;
}

VoxelGrid::Blocks VoxelGrid::blocksAcross(const Box& box) const
{
    const Eigen::AlignedBox3i inside{
        (box.min() / this->block_m).array().ceil().cast<int>(),
        (box.max() / this->block_m).array().floor().cast<int>() - 1};
    Blocks found;

    for (const Region& region : this->regions)
    {
        if (!inside.contains(region.extent))
        {
            std::ranges::copy_if(
                region.blocks,
                std::back_inserter(found),
                [&](const Block* block)
                { return !inside.contains(block->place); });
        }
    }

    return found;
}

template<typename See>
void VoxelGrid::forEachRegion(
    const Vector3i& first,
    const Vector3i& last,
    See&& see) const
{
    const Vector3i sides = last - first + Vector3i::Ones();

    // A box can be so large that looking at all there are takes less
    if (sides.cast<double>().prod() > static_cast<double>(this->regions.size()))
    {
        const Eigen::AlignedBox3i wanted{first, last};

        for (const Region& region : this->regions)
        {
            if (wanted.contains(region.place))
            {
                see(region);
            }
        }

        return;
    }

    Vector3i place;
    for (place.x() = first.x(); place.x() <= last.x(); place.x()++)
    {
        for (place.y() = first.y(); place.y() <= last.y(); place.y()++)
        {
            for (place.z() = first.z(); place.z() <= last.z(); place.z()++)
            {
                const auto found = this->region_at.find(place);
                if (found != this->region_at.end())
                {
                    see(this->regions[found->second]);
                }
            }
        }
    }
}

VoxelGrid::Block* VoxelGrid::findBlock(const Vector3i& place) const
{
    const auto found = this->blocks.find(place);
    return found == this->blocks.end() ? nullptr : found->second.get();
}

VoxelGrid::Block* VoxelGrid::createBlock(const Vector3i& place)
{
    auto& block = this->blocks[place];
    block = std::make_unique<Block>();
    block->place = place;

    const auto [at, is_new] =
        this->region_at.try_emplace(blockAt(place), this->regions.size());
    if (is_new)
    {
        this->regions.push_back({.place = at->first});
    }

    Region& region = this->regions[at->second];
    region.extent.extend(place);
    region.blocks.insert(
        std::ranges::lower_bound(
            region.blocks,
            alongCurve(place),
            {},
            alongCurveOf),
        block.get());
    return block.get();
}

void VoxelGrid::removeBlock(const Vector3i& place)
{
    const auto at = this->region_at.find(blockAt(place));
    Region& region = this->regions[at->second];
    region.blocks.erase(
        std::ranges::lower_bound(
            region.blocks,
            alongCurve(place),
            {},
            alongCurveOf));

    if (region.blocks.empty())  // the last one takes its place
    {
        this->region_at[this->regions.back().place] = at->second;
        std::swap(region, this->regions.back());
        this->regions.pop_back();
        this->region_at.erase(at);
    }

    this->blocks.erase(place);
}


// --- Voxels ------------------------------------------------------------------

Voxel* VoxelGrid::findVoxel(const Vector3i& cell) const
{
    Block* block = this->findBlock(blockAt(cell));
    const bool is_there =
        block && block->used_rows[rowInBlock(cell)] >> (cell.z() & 7) & 1;
    return is_there ? &block->voxels[block->indices[indexInBlock(cell)]]
                    : nullptr;
}

Voxel* VoxelGrid::findMergeable(const Vector3f& point, const Vector3i& cell)
    const
{
    constexpr float MERGE_REACH = 0.7f;  // in cells

    float closest_m = MERGE_REACH * this->cell_m;
    Voxel* closest = nullptr;

    this->forEachAround(
        cell,
        1,
        [&](Voxel& voxel)
        {
            const float distance_m = (voxel.point - point).norm();
            if (distance_m < closest_m)
            {
                closest_m = distance_m;
                closest = &voxel;
            }
        });

    return closest;
}

void VoxelGrid::createVoxel(const Vector3f& point, const Vector3i& cell)
{
    const uint8_t num_neighbours = this->tellNeighbours(cell, 1);

    Block* block = this->findBlock(blockAt(cell));
    if (!block)
    {
        block = this->createBlock(blockAt(cell));
    }

    block->used_rows[rowInBlock(cell)] |= 1 << (cell.z() & 7);
    block->indices[indexInBlock(cell)] =
        static_cast<uint16_t>(block->voxels.size());
    block->voxels.push_back(
        {.point = point,
         .cell = cell,
         .num_hits = 1,
         .num_neighbours = num_neighbours});
    this->num_voxels++;
}

void VoxelGrid::remove(const std::vector<Location>& locations)
{
    // From the back, since the last one fills the gap
    for (const Location& location : std::views::reverse(locations))
    {
        this->removeVoxel(*location.block, location.index);

        if (location.block->voxels.empty())
        {
            this->removeBlock(Vector3i{location.block->place});
        }
    }
}

void VoxelGrid::removeVoxel(Block& block, size_t index)
{
    const Vector3i cell = block.voxels[index].cell;
    const Voxel& last = block.voxels.back();

    block.used_rows[rowInBlock(cell)] &= ~(1 << (cell.z() & 7));
    block.indices[indexInBlock(last.cell)] = static_cast<uint16_t>(index);
    block.voxels[index] = last;
    block.voxels.pop_back();

    this->num_voxels--;
    this->tellNeighbours(cell, -1);
}

/* That there is one more now, or less. Returns how many they are. */
uint8_t VoxelGrid::tellNeighbours(const Vector3i& cell, int change) const
{
    uint8_t num_neighbours = 0;
    this->forEachAround(
        cell,
        SURFACE_REACH,
        [&](Voxel& voxel)
        {
            if ((voxel.cell - cell).squaredNorm() <= MOST_NEIGHBOUR_DISTANCE)
            {
                voxel.num_neighbours += change;
                voxel.is_surface_outdated = true;
                num_neighbours++;
            }
        });
    return num_neighbours;
}


// --- Surfaces ----------------------------------------------------------------

Surface VoxelGrid::fitSurface(const Voxel& voxel) const
{
    constexpr int LEAST_POINTS = 5;
    // A single ring's points are on a line, which lies in any plane
    constexpr float LEAST_WIDTH = 0.05f;

    const float reach_m =
        (static_cast<float>(SURFACE_REACH) + 0.5f) * this->cell_m;
    Eigen::Matrix3f squares = Eigen::Matrix3f::Zero();
    Vector3f sum = Vector3f::Zero();
    int num_points = 0;

    this->forEachAround(
        voxel.cell,
        SURFACE_REACH,
        [&](const Voxel& other)
        {
            const Vector3f offset = other.point - voxel.point;
            if (offset.squaredNorm() < reach_m * reach_m)
            {
                squares.noalias() += offset * offset.transpose();
                sum += offset;
                num_points++;
            }
        });

    Surface surface;

    if (num_points < LEAST_POINTS)
    {
        return surface;
    }

    const auto count = static_cast<float>(num_points);
    const Vector3f mean = sum / count;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> solver;
    solver.computeDirect(squares / count - mean * mean.transpose());

    // Across the plane, and in it the lesser and the greater
    const Vector3f variances = solver.eigenvalues();
    surface.normal = solver.eigenvectors().col(0);

    if (variances[1] > LEAST_WIDTH * variances[2])
    {
        surface.curvature = std::max(0.f, variances[0]) / variances.sum();
    }

    return surface;
}


// --- Neighbours --------------------------------------------------------------

/* Calls see(Voxel&) for a block's voxels between two cells, counted from the
 * block's corner. */
template<typename See>
static void forEachBetween(
    VoxelGrid::Block& block,
    const Vector3i& first,
    const Vector3i& last,
    See& see)
{
    const uint32_t along_z = (2u << last.z()) - (1u << first.z());

    for (int x = first.x(); x <= last.x(); x++)
    {
        for (int y = first.y(); y <= last.y(); y++)
        {
            const int row = x << 3 | y;
            uint32_t used = block.used_rows[row] & along_z;

            for (; used; used &= used - 1)
            {
                see(block.voxels
                        [block.indices[row << 3 | std::countr_zero(used)]]);
            }
        }
    }
}

/* Calls see(Voxel&) for those up to so many cells away along each axis. */
template<typename See>
void VoxelGrid::forEachAround(const Vector3i& cell, int reach, See&& see) const
{
    const Vector3i first = cell - Vector3i::Constant(reach);
    const Vector3i last = cell + Vector3i::Constant(reach);
    const Vector3i from = blockAt(first);
    const Vector3i to = blockAt(last);

    Vector3i place;
    for (place.x() = from.x(); place.x() <= to.x(); place.x()++)
    {
        for (place.y() = from.y(); place.y() <= to.y(); place.y()++)
        {
            for (place.z() = from.z(); place.z() <= to.z(); place.z()++)
            {
                if (Block* block = this->findBlock(place))
                {
                    const Vector3i corner = place * BLOCK_SIDE;
                    forEachBetween(
                        *block,
                        (first - corner).cwiseMax(0),
                        (last - corner).cwiseMin(BLOCK_SIDE - 1),
                        see);
                }
            }
        }
    }
}

}  // namespace lance::perception
