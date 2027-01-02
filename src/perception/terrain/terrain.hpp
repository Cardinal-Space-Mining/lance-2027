// Cardinal Space Mining Club, LANCE 2027. MIT license.

// From the map to the ground as the robot plans on it. The rules are Brandon's,
// of the hands-free program, for a map that forgets what is gone by itself:
//
//  1. A cell is as high as what most beams hit in it. Never seen stays unknown.
//     Somebody who walks by stands on ground that was hit more often, and is a
//     rock for as long as the map has them.
//  2. The ground level is the median of that, over a square of 0.95 m.
//  3. A rock stands out of it, and its foot belongs to it.
//  4. A crater is lower than its surroundings on all sides.
//  5. Where the robot has driven the soil is heaped up and dug out: only higher
//     things count there, no craters, and what was there before it came.

#pragma once

#include <Eigen/Geometry>

#include "common/geometry.hpp"
#include "common/params.hpp"
#include "perception/map/sparse_map.hpp"
#include "perception/terrain/cells.hpp"
#include "perception/terrain/terrain_grid.hpp"
#include "robot/robot_model.hpp"


namespace lance::perception
{

struct TerrainParams
{
    double resolution_m{0.05};
    double size_m{16.};
    double rock_step_m{0.055};
    double own_rock_step_m{0.11};
    double crater_depth_m{0.04};
    double steepest_deg{25.};

    void describe(ParamSet& set);
};

class Terrain
{
public:
    Terrain(const RobotModel& robot, const TerrainParams& params);

public:
    void addPose(const Eigen::Isometry3d& map_from_base);
    void update(const SparseMap& map, int64_t stamp_ns);

    /* For a new map in the same frame. */
    void clear();
    /* For a new frame. */
    void startAgain();

    const TerrainGrid& grid() const { return this->terrain; }

protected:
    void followRobot();
    void look(const SparseMap& map);
    void followGround();
    void measureHeights();
    void measureRises();
    void markSteps();
    void findRocks();
    void findCraters();
    void findSteepGround();
    void setCosts();
    void rememberNaturalKinds();

    bool isRock(const Cells& patch) const;
    void markPatch(const Cells& patch, uint8_t kind);
    /* The robot was here, and nothing of the kind before it came. */
    bool isDisturbed(size_t cell, uint8_t kind) const;
    /* The heights without rocks, and without heaps. */
    std::vector<int16_t> groundWithoutRocks() const;
    int toCells(double length_m) const;
    int toNumCells(double area_m2) const;

    bool isOutermost(uint32_t cell) const;
    size_t width() const { return static_cast<size_t>(this->terrain.size.x()); }

protected:
    /* A point of the map over a cell. */
    struct Sighting
    {
        uint32_t cell;
        int16_t height_mm;
        uint16_t num_hits;
    };

protected:
    const RobotModel& robot;
    const TerrainParams params;
    const int16_t rock_step_mm;
    const int16_t own_rock_step_mm;

    Eigen::Vector3d robot_at{Eigen::Vector3d::Zero()};
    TerrainGrid terrain;
    std::vector<Sighting> sightings;
    std::vector<int16_t> ground_mm;  // roughly, to tell it from ceilings
    std::vector<uint16_t> most_hits;
    std::vector<int16_t> level_mm;
    std::vector<int16_t>
        rise_mm;  // of the highest thing in a cell over the level

    Marks is_own;
    std::vector<uint8_t> natural_kind;
};

}  // namespace lance::perception
