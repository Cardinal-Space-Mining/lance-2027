// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Which cells of a grid the robot's outline touches, standing or on its way
// through several poses.

#pragma once

#include <vector>

#include "robot/robot_model.hpp"


namespace lance::autonomy
{

struct Cell
{
    int column{0};
    int row{0};
};

/* Neighbouring cells of one row, `end` is the first one that isn't in it. */
struct Run
{
    int row{0};
    int begin{0};
    int end{0};
};

using Footprint = std::vector<Run>;

/* Every cell that the outline touches at one of the poses or between two that
 * are as close as posesBetween makes them. Poses and cells count from the corner
 * of the same cell. */
Footprint footprintOf(
    const RobotModel& robot,
    const std::vector<Pose2>& poses,
    double resolution_m);

size_t numCells(const Footprint& footprint);

/* From the middle of the robot to its farthest corner. */
double reachOf(const RobotModel& robot);

/* Poses from one to the other, so close together that no corner of the robot
 * moves more than 1.5 cm in between. Without the first one. */
std::vector<Pose2>
    posesBetween(const RobotModel& robot, const Pose2& from, const Pose2& to);

}  // namespace lance::autonomy
