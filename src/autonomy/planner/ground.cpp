// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "autonomy/planner/ground.hpp"

#include <algorithm>
#include <cmath>


namespace lance::autonomy
{

using perception::COST_BLOCKED;
using perception::COST_UNKNOWN;
using perception::TerrainGrid;

Ground::Ground(
    const TerrainGrid& grid,
    const RobotModel& robot,
    const Pose2& robot_at,
    double room_m,
    double clearance_m,
    bool may_cross_craters) :
    resolution_m{grid.resolution_m},
    origin_x_m{grid.origin_m.x()},
    origin_y_m{grid.origin_m.y()},
    width{grid.size.x()},
    height{grid.size.y()}
{
    const Cell at = this->cellAt(robot_at);
    const Footprint under_robot =
        footprintOf(robot, {this->withinCell(robot_at)}, this->resolution_m);

    Mask marked(grid.cost.size());
    std::transform(
        grid.cost.begin(),
        grid.cost.end(),
        marked.begin(),
        [](uint8_t cost) { return cost == COST_BLOCKED; });
    this->clear(marked, at, under_robot);

    Mask obstacles = marked;
    for (size_t cell = 0; may_cross_craters && cell < obstacles.size(); cell++)
    {
        constexpr uint8_t OTHERS = perception::KIND_ROCK |
                                   perception::KIND_STEEP |
                                   perception::KIND_LEARNED;
        const uint8_t kind = grid.kind[cell];
        const bool is_just_crater =
            (kind & perception::KIND_CRATER) && !(kind & OTHERS);
        obstacles[cell] = obstacles[cell] && !is_just_crater;
    }

    Mask blocked = this->withRoom(obstacles, room_m);
    this->clear(blocked, at, under_robot);

    this->addUp(grid, blocked, this->withRoom(marked, clearance_m));
}

Under Ground::look(const Cell& at, const Footprint& footprint) const
{
    Under under;

    for (const Run& run : footprint)
    {
        const int row = at.row + run.row;
        const int begin = at.column + run.begin;
        const int end = at.column + run.end;
        if (row < 0 || row >= this->height || begin < 0 || end > this->width)
        {
            under.num_blocked++;
            return under;
        }

        const Sums* sums_of_row =
            &this->sums[static_cast<size_t>(row * (this->width + 1))];
        const Sums& before = sums_of_row[begin];
        const Sums& after = sums_of_row[end];

        under.num_blocked += after.num_blocked - before.num_blocked;
        if (!under.isFree())
        {
            return under;
        }

        under.num_cells += static_cast<size_t>(end - begin);
        under.num_near += after.num_near - before.num_near;
        under.num_unknown += after.num_unknown - before.num_unknown;
        under.cost += after.cost - before.cost;
    }

    return under;
}

bool Ground::isFree(const RobotModel& robot, const Pose2& pose) const
{
    return this
        ->look(
            this->cellAt(pose),
            footprintOf(robot, {this->withinCell(pose)}, this->resolution_m))
        .isFree();
}

Cell Ground::cellAt(const Pose2& pose) const
{
    return {
        static_cast<int>(
            std::floor((pose.x_m - this->origin_x_m) / this->resolution_m)),
        static_cast<int>(
            std::floor((pose.y_m - this->origin_y_m) / this->resolution_m))};
}

Pose2 Ground::withinCell(const Pose2& pose) const
{
    const Cell cell = this->cellAt(pose);
    return {
        pose.x_m - this->origin_x_m - cell.column * this->resolution_m,
        pose.y_m - this->origin_y_m - cell.row * this->resolution_m,
        pose.heading_rad};
}

bool Ground::contains(const Cell& cell) const
{
    return cell.column >= 0 && cell.column < this->width && cell.row >= 0 &&
           cell.row < this->height;
}

bool Ground::isBlocked(const Cell& cell) const
{
    return !this->look(
                    cell,
                    {
                        {0, 0, 1}
    })
                .isFree();
}

size_t Ground::indexOf(const Cell& cell) const
{
    return static_cast<size_t>(cell.row * this->width + cell.column);
}

/* With the cells around each marked one that are, edge to edge, closer than
 * this. */
Ground::Mask Ground::withRoom(const Mask& blocked, double room_m) const
{
    if (room_m <= 0.)
    {
        return blocked;
    }

    const double room_cells = room_m / this->resolution_m;
    const int reach = static_cast<int>(std::ceil(room_cells));
    std::vector<Cell> around;

    for (int row = -reach; row <= reach; row++)
    {
        for (int column = -reach; column <= reach; column++)
        {
            const double gap = std::hypot(
                std::max(0, std::abs(row) - 1),
                std::max(0, std::abs(column) - 1));

            if (gap < room_cells)
            {
                around.push_back({column, row});
            }
        }
    }

    Mask grown(blocked.size(), 0);

    for (int row = 0; row < this->height; row++)
    {
        for (int column = 0; column < this->width; column++)
        {
            if (!blocked[this->indexOf({column, row})])
            {
                continue;
            }

            for (const Cell& offset : around)
            {
                const Cell cell{column + offset.column, row + offset.row};
                if (this->contains(cell))
                {
                    grown[this->indexOf(cell)] = 1;
                }
            }
        }
    }

    return grown;
}

void Ground::clear(Mask& mask, const Cell& at, const Footprint& footprint) const
{
    for (const Run& run : footprint)
    {
        for (int i = run.begin; i < run.end; i++)
        {
            const Cell cell{at.column + i, at.row + run.row};
            if (this->contains(cell))
            {
                mask[this->indexOf(cell)] = 0;
            }
        }
    }
}

void Ground::addUp(
    const TerrainGrid& grid,
    const Mask& blocked,
    const Mask& near)
{
    this->sums.reserve(static_cast<size_t>((this->width + 1) * this->height));

    for (int row = 0; row < this->height; row++)
    {
        Sums so_far;
        this->sums.push_back(so_far);

        for (int column = 0; column < this->width; column++)
        {
            const size_t cell = this->indexOf({column, row});
            const uint8_t cost = grid.cost[cell];

            so_far.num_blocked += blocked[cell];
            so_far.num_near += near[cell];
            so_far.num_unknown += (cost == COST_UNKNOWN);
            so_far.cost += cost < COST_BLOCKED ? cost : 0;
            this->sums.push_back(so_far);
        }
    }
}

}  // namespace lance::autonomy
