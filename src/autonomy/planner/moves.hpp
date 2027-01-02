// Cardinal Space Mining Club, LANCE 2027. MIT license.

// What the robot can do next: turn on the spot, go straight, go round a bend.
// Every move starts and ends at one of 32 headings and goes a whole number of
// cells, so that the planner can string them together.

#pragma once

#include <array>
#include <vector>

#include "autonomy/planner/footprint.hpp"


namespace lance::autonomy
{

enum class Gear : uint8_t
{
    Turn,  // on the spot
    Ahead,
    Back
};

struct Move
{
    Gear gear{Gear::Turn};
    int to_heading{0};
    int columns{0};
    int rows{0};
    double length_m{0.};
    double turn_rad{0.};
    std::vector<Pose2> poses;  // on the way, from where it begins
    Footprint footprint;       // of all of them
};

class MoveTable
{
public:
    static constexpr int NUM_HEADINGS = 32;
    using Moves = std::vector<Move>;

public:
    /* `within_cell`: where in its cell the robot is, at the start and so after
     * every move. */
    MoveTable(
        const RobotModel& robot,
        const Pose2& within_cell,
        double resolution_m);

public:
    const Moves& from(int heading) const
    {
        return this->moves[static_cast<size_t>(heading)];
    }

    static double headingRad(int heading);
    /* The two that it lies between. */
    static std::array<int, 2> headingsBeside(double heading_rad);

protected:
    Move turn(int from_heading, int change) const;
    Move straight(int heading, Gear gear) const;
    Move bend(int from_heading, int change, Gear gear) const;
    /* Gives it poses, length, turn and footprint. */
    void addWay(Move& move, const std::vector<Pose2>& way) const;

protected:
    const RobotModel& robot;
    const Pose2 within_cell;
    const double resolution_m;
    std::array<Moves, NUM_HEADINGS> moves;
};

}  // namespace lance::autonomy
