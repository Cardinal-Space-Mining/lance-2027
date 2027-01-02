// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Points on a grid of small cubes, the voxels: at most one in each, the mean of
// what was seen there, and which surface those around it form.
//
// They are stored in blocks of 8 x 8 x 8. Nearly all work goes from a voxel to
// those around it, which are then close in the computer's memory too. Blocks are
// found through regions of 8 x 8 x 8 blocks, so that what a scan costs doesn't
// depend on how large the map is.

#pragma once

#include <array>
#include <cstdint>
#include <limits>
#include <memory>
#include <unordered_map>
#include <vector>

#include <Eigen/Geometry>


namespace lance::perception
{

/* The plane through the points around one. */
struct Surface
{
    Eigen::Vector3f normal{Eigen::Vector3f::Zero()};
    /* The share of the points' variance across the plane: 0 if it is flat, up to
     * 1/3 if there is none. NaN if they are too few or on a line. */
    float curvature{std::numeric_limits<float>::quiet_NaN()};

    /* Never for NaN. */
    bool isFlat() const { return this->curvature < 0.04f; }
};

struct Voxel
{
    Eigen::Vector3f point;
    Eigen::Vector3i cell;

    uint16_t num_hits{0};
    uint8_t num_neighbours{0};  // up to 2.5 cells away

    // Since the last hit: how often it was hidden or alone, and how often a beam
    // made it unlikely
    uint8_t num_misses{0};
    uint8_t num_doubts{0};
    bool is_surface_outdated{true};
    Surface surface;  // ask VoxelGrid::surfaceAt()
};

class VoxelGrid
{
public:
    using Box = Eigen::AlignedBox3f;

    static constexpr int BLOCK_SIDE = 8;

    struct Block
    {
        Eigen::Vector3i place;  // in blocks
        std::vector<Voxel> voxels;

        // A row of bits along z for every x and y: whether there is a voxel. And
        // where in there it is
        std::array<uint8_t, BLOCK_SIDE * BLOCK_SIDE> used_rows{};
        std::array<uint16_t, BLOCK_SIDE * BLOCK_SIDE * BLOCK_SIDE> indices;
    };
    using Blocks = std::vector<Block*>;

public:
    explicit VoxelGrid(float cell_m);

public:
    size_t size() const { return this->num_voxels; }
    void clear();

    /* Counts towards the voxel it is in, or one very close beside it. */
    void add(const Eigen::Vector3f& point);

    /* Those close to each other come close after each other here, and below. */
    Blocks allBlocks() const;
    /* Those that a box touches. */
    Blocks blocksIn(const Box& box) const;
    /* Those that aren't wholly inside. */
    Blocks blocksAcross(const Box& box) const;

    /* A voxel, by its block and its place in there. */
    struct Location
    {
        Block* block;
        size_t index;
    };
    /* In the order in which they are in their blocks. */
    void remove(const std::vector<Location>& locations);

    const Surface& surfaceAt(Voxel& voxel) const
    {
        if (voxel.is_surface_outdated)
        {
            voxel.surface = this->fitSurface(voxel);
            voxel.is_surface_outdated = false;
        }

        return voxel.surface;
    }

protected:
    struct PlaceHash
    {
        size_t operator()(const Eigen::Vector3i& place) const;
    };

    /* The blocks in a cube of 8 to a side. */
    struct Region
    {
        Eigen::Vector3i place;  // in regions
        // Sorted along a curve that fills space. Going through them in this order
        // is a tenth faster, as their neighbours are still at hand
        Blocks blocks;
        // From which to which there are any, or were once. The ground is flat: it
        // is well within limits above and below that go through every region
        Eigen::AlignedBox3i extent;
    };

protected:
    Block* findBlock(const Eigen::Vector3i& place) const;
    Block* createBlock(const Eigen::Vector3i& place);
    void removeBlock(const Eigen::Vector3i& place);
    /* Calls see(const Region&) for those between two, counted in regions. */
    template<typename See>
    void forEachRegion(
        const Eigen::Vector3i& first,
        const Eigen::Vector3i& last,
        See&& see) const;
    Voxel* findVoxel(const Eigen::Vector3i& cell) const;
    Voxel* findMergeable(
        const Eigen::Vector3f& point,
        const Eigen::Vector3i& cell) const;

    void createVoxel(const Eigen::Vector3f& point, const Eigen::Vector3i& cell);
    void removeVoxel(Block& block, size_t index);
    uint8_t tellNeighbours(const Eigen::Vector3i& cell, int change) const;

    Surface fitSurface(const Voxel& voxel) const;

    template<typename See>
    void forEachAround(const Eigen::Vector3i& cell, int reach, See&& see) const;

protected:
    const float cell_m;
    const float block_m;

    size_t num_voxels{0};
    std::unordered_map<Eigen::Vector3i, std::unique_ptr<Block>, PlaceHash>
        blocks;
    // Every scan goes through all of them, so they are in one piece
    std::vector<Region> regions;
    std::unordered_map<Eigen::Vector3i, size_t, PlaceHash> region_at;
};

}  // namespace lance::perception
