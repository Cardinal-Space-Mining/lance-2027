// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "autonomy/planner/footprint.hpp"

#include <algorithm>
#include <cmath>


namespace lance::autonomy
{

namespace
{

using Vec2 = Eigen::Vector2d;
using Corners = std::array<Vec2, 4>;

/* How far a corner goes at most from one pose of a way to the next. Half of it
 * on every side of the outline covers what lies between the two. */
constexpr double MAX_STEP_M = 0.015;

/* A square of cells around cell (0, 0). */
class CellSet
{
public:
    explicit CellSet(int reach) :
        reach{reach},
        side{2 * reach + 1},
        is_touched(static_cast<size_t>(side * side), 0)
    {
    }

public:
    /* Corners in cells. */
    void add(const Corners& corners)
    {
        const auto [lowest, highest] = std::minmax_element(
            corners.begin(),
            corners.end(),
            [](const Vec2& a, const Vec2& b) { return a.y() < b.y(); });
        const int last_row = toCell(highest->y());

        for (int row = toCell(lowest->y()); row <= last_row; row++)
        {
            this->addRow(corners, row);
        }
    }

    Footprint toRuns() const
    {
        Footprint runs;

        for (int row = -this->reach; row <= this->reach; row++)
        {
            bool is_inside = false;

            for (int column = -this->reach; column <= this->reach; column++)
            {
                const bool is_set =
                    this->is_touched[this->indexOf(row, column)];
                if (is_set && !is_inside)
                {
                    runs.push_back({row, column, column});
                }
                if (is_set)
                {
                    runs.back().end = column + 1;
                }

                is_inside = is_set;
            }
        }

        return runs;
    }

protected:
    static int toCell(double place)
    {
        return static_cast<int>(std::floor(place));
    }

    size_t indexOf(int row, int column) const
    {
        return static_cast<size_t>(
            (row + this->reach) * this->side + column + this->reach);
    }

    /* What of the rectangle lies in the row: between its sides' outermost
     * points there. */
    void addRow(const Corners& corners, int row)
    {
        double left = this->reach;
        double right = -this->reach;

        for (size_t i = 0; i < corners.size(); i++)
        {
            const Vec2& from = corners[i];
            const Vec2 way = corners[(i + 1) % corners.size()] - from;
            double enters = 0.;
            double leaves = 1.;

            if (std::abs(way.y()) > 1e-9)
            {
                const double at_bottom = (row - from.y()) / way.y();
                const double at_top = (row + 1 - from.y()) / way.y();
                enters = std::max(0., std::min(at_bottom, at_top));
                leaves = std::min(1., std::max(at_bottom, at_top));
            }
            else if (from.y() < row || from.y() > row + 1)
            {
                continue;
            }
            if (enters > leaves)
            {
                continue;
            }

            for (const double share : {enters, leaves})
            {
                left = std::min(left, from.x() + share * way.x());
                right = std::max(right, from.x() + share * way.x());
            }
        }

        if (left <= right)
        {
            std::fill_n(
                &this->is_touched[this->indexOf(row, toCell(left))],
                toCell(right) - toCell(left) + 1,
                1);
        }
    }

protected:
    int reach;
    int side;
    std::vector<uint8_t> is_touched;
};

Corners cornersAt(const Pose2& pose, const OutlineSection& section)
{
    const Eigen::Rotation2Dd turned{pose.heading_rad};
    const Vec2 place{pose.x_m, pose.y_m};
    const double rear_x_m = section.rear_x_m - MAX_STEP_M / 2.;
    const double front_x_m = section.front_x_m + MAX_STEP_M / 2.;
    const double half_width_m = section.half_width_m + MAX_STEP_M / 2.;

    return {
        place + turned * Vec2{ rear_x_m, -half_width_m},
        place + turned * Vec2{front_x_m, -half_width_m},
        place + turned * Vec2{front_x_m,  half_width_m},
        place + turned * Vec2{ rear_x_m,  half_width_m}
    };
}

}  // namespace


Footprint footprintOf(
    const RobotModel& robot,
    const std::vector<Pose2>& poses,
    double resolution_m)
{
    double farthest_m = 0.;

    for (const Pose2& pose : poses)
    {
        farthest_m =
            std::max({farthest_m, std::abs(pose.x_m), std::abs(pose.y_m)});
    }

    CellSet cells{static_cast<int>(
        std::ceil((farthest_m + reachOf(robot) + MAX_STEP_M) / resolution_m))};

    for (const Pose2& pose : poses)
    {
        for (const OutlineSection& section : robot.outline)
        {
            Corners corners = cornersAt(pose, section);
            for (Vec2& corner : corners)
            {
                corner /= resolution_m;
            }

            cells.add(corners);
        }
    }

    return cells.toRuns();
}

size_t numCells(const Footprint& footprint)
{
    size_t num_cells = 0;

    for (const Run& run : footprint)
    {
        num_cells += static_cast<size_t>(run.end - run.begin);
    }

    return num_cells;
}

double reachOf(const RobotModel& robot)
{
    double reach_m = 0.;

    for (const OutlineSection& section : robot.outline)
    {
        reach_m = std::max(
            {reach_m,
             std::hypot(section.rear_x_m, section.half_width_m),
             std::hypot(section.front_x_m, section.half_width_m)});
    }

    return reach_m;
}

std::vector<Pose2>
    posesBetween(const RobotModel& robot, const Pose2& from, const Pose2& to)
{
    const double turn_rad = wrapAngle(to.heading_rad - from.heading_rad);
    const double way_m = std::hypot(to.x_m - from.x_m, to.y_m - from.y_m) +
                         std::abs(turn_rad) * reachOf(robot);
    const int num_steps =
        std::max(1, static_cast<int>(std::ceil(way_m / MAX_STEP_M)));

    std::vector<Pose2> poses;

    for (int i = 1; i <= num_steps; i++)
    {
        const double share = static_cast<double>(i) / num_steps;
        poses.push_back(
            {from.x_m + share * (to.x_m - from.x_m),
             from.y_m + share * (to.y_m - from.y_m),
             wrapAngle(from.heading_rad + share * turn_rad)});
    }

    return poses;
}

}  // namespace lance::autonomy
