// Cardinal Space Mining Club, LANCE 2027. MIT license.

// A scan of a flat arena with four stones, worked out on the spot. For
// source:=bench: the whole program runs on a laptop with no robot, no
// simulator and no recording. It teaches nothing about real ground.

#pragma once

#include "common/geometry.hpp"
#include "lidar/scan.hpp"
#include "robot/arena.hpp"
#include "robot/robot_model.hpp"


namespace lance::lidar
{

Scan makeBenchScan(
    const RobotModel& robot,
    const Arena& arena,
    const Pose2& map_from_base,
    int64_t stamp_ns);

}  // namespace lance::lidar
