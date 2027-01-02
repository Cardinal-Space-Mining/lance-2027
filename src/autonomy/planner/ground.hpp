// Cardinal Space Mining Club, LANCE 2027. MIT license.

// The terrain grid, prepared for the planner's one question, which it asks some
// million times: what is under these cells?

#pragma once

#include <cstdint>
#include <vector>

#include "autonomy/planner/footprint.hpp"
#include "perception/terrain/terrain_grid.hpp"


namespace lance::autonomy
{

/* What lies under a footprint. */
struct Under
{
    size_t num_cells{0};
    uint32_t num_blocked{0};
    uint32_t num_near{0};     // close to something blocked
    uint32_t num_unknown{0};  // never seen
    uint32_t cost{0};         // of the known cells together, up to 253 each

    bool isFree() const { return this->num_blocked == 0; }
    double shareOf(uint32_t part) const
    {
        return part == 0 ? 0.
                         : static_cast<double>(part) /
                               static_cast<double>(this->num_cells);
    }
};

class Ground
{
public:
    /* Blocked is what the grid says, and what is less than `room_m` away from
     * it. Near is what is less than `clearance_m` away. Nothing is blocked where
     * the robot stands: it does stand there. Craters that may be crossed are near
     * something and not blocked, so they cost much and are driven slowly. */
    Ground(
        const perception::TerrainGrid& grid,
        const RobotModel& robot,
        const Pose2& robot_at,
        double room_m,
        double clearance_m,
        bool may_cross_craters);

public:
    Under look(const Cell& at, const Footprint& footprint) const;

    /* For a robot at any place in the grid. */
    bool isFree(const RobotModel& robot, const Pose2& pose) const;

    Cell cellAt(const Pose2& pose) const;
    /* Seen from the corner of its cell. */
    Pose2 withinCell(const Pose2& pose) const;

    bool contains(const Cell& cell) const;
    bool isBlocked(const Cell& cell) const;

public:
    const double resolution_m;
    const double origin_x_m;
    const double origin_y_m;
    const int width;
    const int height;

protected:
    /* Of all cells before this one in its row, so that a run of cells is the
     * difference of two. */
    struct Sums
    {
        uint32_t num_blocked{0};
        uint32_t num_near{0};
        uint32_t num_unknown{0};
        uint32_t cost{0};
    };
    using Mask = std::vector<uint8_t>;

    size_t indexOf(const Cell& cell) const;
    Mask withRoom(const Mask& blocked, double room_m) const;
    void clear(Mask& mask, const Cell& at, const Footprint& footprint) const;
    void addUp(
        const perception::TerrainGrid& grid,
        const Mask& blocked,
        const Mask& near);

protected:
    std::vector<Sums> sums;  // one more in each row than there are cells
};

}  // namespace lance::autonomy
