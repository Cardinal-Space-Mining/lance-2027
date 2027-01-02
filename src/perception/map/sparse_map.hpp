// Cardinal Space Mining Club, LANCE 2027. MIT license.

// The arena as the LiDAR sees it, in points 2 cm apart. Every scan adds what it
// hit, and removes what its beams went through: so the map follows the ground as
// it is dug, and forgets who walked by.
//
// What a scan says about a point of the map:
//  1. A beam ends on it: it stays.
//  2. A beam goes through the surface that it is on and ends further away: it is
//     gone. Beams that only graze a surface say nothing.
//  3. A beam ends a little in front of it: there is a new surface, and the old
//     one goes, which keeps surfaces thin. Further behind it is out of sight and
//     stays, unless it was hardly ever hit: below the ground there are
//     reflections, where no beam could ever go through them.
//  4. A beam passes straight below it, or close beside it, and carries on: it
//     hangs in the air. That is less certain, so it takes as many of them as
//     the point was hit before, up to a few.
//  5. Nothing, for a while, and it was hit once or twice with hardly anything
//     around it: there never was anything. The LiDAR reports such points when a
//     beam meets two surfaces at once, and in dust.

#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include <Eigen/Geometry>

#include "common/params.hpp"
#include "perception/map/beam_index.hpp"
#include "perception/map/voxel_grid.hpp"
#include "perception/odometry/surfaces.hpp"
#include "robot/robot_model.hpp"


namespace lance::perception
{

struct SparseMapParams
{
    double cell_m{0.02};
    double range_m{4.};
    double beam_radius_rad{0.015};
    double beam_radius_m{0.008};
    double surface_thickness_m{0.02};
    double replaced_depth_m{0.05};
    double kept_range_m{9.};
    double kept_height_m{1.};

    void describe(ParamSet& set);
};

class SparseMap
{
public:
    SparseMap(const RobotModel& robot, const SparseMapParams& params);

public:
    /* The points in the robot's frame, without those on the robot itself. */
    void addScan(const Eigen::Isometry3d& map_from_base, const Points& points);
    void clear() { this->voxels.clear(); }

    size_t numPoints() const { return this->voxels.size(); }

    /* Calls see(const Voxel&) for every point of the map. */
    template<typename See>
    void forEach(See&& see) const
    {
        forEachOf(this->voxels.allBlocks(), see);
    }

    /* For those in a box, and for a few around it. */
    template<typename See>
    void forEachIn(const VoxelGrid::Box& box, See&& see) const
    {
        forEachOf(this->voxels.blocksIn(box), see);
    }

protected:
    /* A point of the map, as seen from the LiDAR. */
    struct Target
    {
        Eigen::Vector3f place;
        Eigen::Vector3f direction;
        float range_m;
    };

    /* What the beams of one scan say about a point. */
    struct Evidence
    {
        bool is_hit{false};
        bool is_passed_through{false};
        bool is_just_missed{false};
        bool is_replaced{false};
        bool is_hidden{false};
    };

protected:
    template<typename See>
    static void forEachOf(const VoxelGrid::Blocks& blocks, See&& see)
    {
        for (const VoxelGrid::Block* block : blocks)
        {
            for (const Voxel& voxel : block->voxels)
            {
                see(voxel);
            }
        }
    }

    void forgetOutside(const VoxelGrid::Box& kept);
    void removeWhatIsGone(const Eigen::Vector3f& lidar);
    template<typename IsGone>
    void removeIf(const VoxelGrid::Blocks& blocks, IsGone&& is_gone);

    bool isGone(Voxel& voxel, const Target& target) const;
    void weigh(
        const Beam& beam,
        const Target& target,
        Voxel& voxel,
        Evidence& evidence) const;
    void weighEnd(float beyond_m, float incidence, Evidence& evidence) const;
    bool isJustMissed(
        const Beam& beam,
        const Target& target,
        float along_m,
        float aside_m,
        Voxel& voxel) const;
    bool isPassedBelow(const Target& target) const;
    bool isItsTurn(const Voxel& voxel) const;

protected:
    const Eigen::Vector3d lidar_at_base;
    const Eigen::Vector3f kept_reach_m;
    const float cell_m;
    const float range_m;
    const float beam_radius_rad;
    const float beam_radius_m;
    const float surface_thickness_m;
    const float replaced_depth_m;

    VoxelGrid voxels;
    BeamIndex beams;
    std::vector<VoxelGrid::Location> gone;
    uint32_t num_scans{0};
};

}  // namespace lance::perception
