// Cardinal Space Mining Club, LANCE 2027. MIT license.

#pragma once

#include "perception/odometry/registration.hpp"


namespace lance::perception
{

/* Where a scan fits best within a radius of a guess, for when the robot has lost
 * its place. The guess has to face the right way: from any heading, a wrong
 * place fitted better than the right one in 20 of 44 tries with KSC's
 * recordings, and often a mirrored one. */
Registration searchPose(
    const Surfaces& scan,
    const Surfaces& map,
    const PointTree& map_tree,
    const Eigen::Isometry3d& guess,
    double radius_m,
    const MatchLimits& limits);

}  // namespace lance::perception
