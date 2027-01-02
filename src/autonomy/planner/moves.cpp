// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "autonomy/planner/moves.hpp"

#include <algorithm>
#include <cmath>


namespace lance::autonomy
{

namespace
{

/* The shortest way from cell to cell along each heading. Headings that don't
 * point from a cell to a cell couldn't be driven straight. */
Cell stepAlong(int heading)
{
    constexpr std::array<Cell, 8> QUARTER{
        {{1, 0}, {4, 1}, {2, 1}, {3, 2}, {1, 1}, {2, 3}, {1, 2}, {1, 4}}
    };

    Cell step = QUARTER[static_cast<size_t>(heading % 8)];

    for (int i = 0; i < heading / 8; i++)
    {
        step = {-step.row, step.column};
    }

    return step;
}

int wrapHeading(int heading)
{
    return (heading + MoveTable::NUM_HEADINGS) % MoveTable::NUM_HEADINGS;
}

}  // namespace


MoveTable::MoveTable(
    const RobotModel& robot,
    const Pose2& within_cell,
    double resolution_m) :
    robot{robot},
    within_cell{within_cell},
    resolution_m{resolution_m}
{
    for (int heading = 0; heading < NUM_HEADINGS; heading++)
    {
        Moves& moves = this->moves[static_cast<size_t>(heading)];

        for (const int change : {-1, 1})
        {
            moves.push_back(this->turn(heading, change));
        }
        for (const Gear gear : {Gear::Ahead, Gear::Back})
        {
            moves.push_back(this->straight(heading, gear));

            for (const int change : {-2, -1, 1, 2})
            {
                moves.push_back(this->bend(heading, change, gear));
            }
        }
    }
}

double MoveTable::headingRad(int heading)
{
    const Cell step = stepAlong(heading);
    return std::atan2(step.row, step.column);
}

std::array<int, 2> MoveTable::headingsBeside(double heading_rad)
{
    int before = 0;

    for (int heading = 1; heading < NUM_HEADINGS; heading++)
    {
        const auto past = [heading_rad](int lattice_heading)
        {
            const double turn_rad = heading_rad - headingRad(lattice_heading);
            return std::fmod(turn_rad + 2. * TWO_PI, TWO_PI);
        };
        if (past(heading) < past(before))
        {
            before = heading;
        }
    }

    return {before, wrapHeading(before + 1)};
}

Move MoveTable::turn(int from_heading, int change) const
{
    Move move{
        .gear = Gear::Turn,
        .to_heading = wrapHeading(from_heading + change)};
    const Pose2 from{0., 0., headingRad(from_heading)};
    const Pose2 to{0., 0., headingRad(move.to_heading)};
    this->addWay(move, {from, to});
    return move;
}

Move MoveTable::straight(int heading, Gear gear) const
{
    const int direction = gear == Gear::Ahead ? 1 : -1;
    const Cell step = stepAlong(heading);
    Move move{
        .gear = gear,
        .to_heading = heading,
        .columns = direction * step.column,
        .rows = direction * step.row};
    const double heading_rad = headingRad(heading);
    const Pose2 to{
        move.columns * this->resolution_m,
        move.rows * this->resolution_m,
        heading_rad};
    this->addWay(
        move,
        {
            {0., 0., heading_rad},
            to
    });
    return move;
}

/* About 20 cm along the old heading and 20 along the new one, with the corner
 * between them rounded off to a parabola, which keeps both headings at its ends. */
Move MoveTable::bend(int from_heading, int change, Gear gear) const
{
    constexpr double LEG_M = 0.2;
    constexpr int NUM_PARTS = 8;

    const int direction = gear == Gear::Ahead ? 1 : -1;
    Move move{.gear = gear, .to_heading = wrapHeading(from_heading + change)};

    const auto legAlong = [&](int heading) -> Eigen::Vector2d
    {
        const Cell step = stepAlong(heading);
        const double step_m =
            std::hypot(step.column, step.row) * this->resolution_m;
        const int num_steps =
            direction *
            std::max(1, static_cast<int>(std::lround(LEG_M / step_m)));
        move.columns += num_steps * step.column;
        move.rows += num_steps * step.row;
        return Eigen::Vector2d{
                   static_cast<double>(num_steps * step.column),
                   static_cast<double>(num_steps * step.row)} *
               this->resolution_m;
    };

    const Eigen::Vector2d first_leg = legAlong(from_heading);
    const Eigen::Vector2d second_leg = legAlong(move.to_heading);
    std::vector<Pose2> way;

    for (int i = 0; i <= NUM_PARTS; i++)
    {
        const double share = static_cast<double>(i) / NUM_PARTS;
        const Eigen::Vector2d place =
            share * (2. - share) * first_leg + share * share * second_leg;
        const Eigen::Vector2d ahead =
            direction * ((1. - share) * first_leg + share * second_leg);
        way.push_back({place.x(), place.y(), std::atan2(ahead.y(), ahead.x())});
    }

    this->addWay(move, way);
    return move;
}

void MoveTable::addWay(Move& move, const std::vector<Pose2>& way) const
{
    for (size_t i = 1; i < way.size(); i++)
    {
        const std::vector<Pose2> part =
            posesBetween(this->robot, way[i - 1], way[i]);
        move.poses.insert(move.poses.end(), part.begin(), part.end());
        move.length_m += std::hypot(
            way[i].x_m - way[i - 1].x_m,
            way[i].y_m - way[i - 1].y_m);
        move.turn_rad +=
            std::abs(wrapAngle(way[i].heading_rad - way[i - 1].heading_rad));
    }

    std::vector<Pose2> in_grid = move.poses;
    for (Pose2& pose : in_grid)
    {
        pose.x_m += this->within_cell.x_m;
        pose.y_m += this->within_cell.y_m;
    }

    move.footprint = footprintOf(this->robot, in_grid, this->resolution_m);
}

}  // namespace lance::autonomy
