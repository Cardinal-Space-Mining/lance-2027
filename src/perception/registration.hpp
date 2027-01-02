// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Where a scan has to be for its surfaces to lie on those of the map.
//
// Generalized ICP (Segal, Haehnel and Thrun, 2009): a point may slide along the
// surface it is on, at no cost, but not leave it. That suits a sensor whose 14
// layers are 5 degrees apart, where the same spot is hardly ever hit twice.
// Methods that match points to points lock onto the layers instead (csm-dev
// notebook/2026-12-lio-comparison).

#pragma once

#include <Eigen/Geometry>

#include "perception/surfaces.hpp"


namespace lance::perception
{

struct MatchLimits
{
    double max_distance_m{0.25};  // nothing closer: no match
    /* A match that is this far off counts a quarter, and less the further.
     * Digging changes the ground that the map remembers. 0: all count alike. */
    double robust_distance_m{0.};
};

struct Registration
{
    Eigen::Isometry3d map_from_scan{Eigen::Isometry3d::Identity()};
    bool has_settled{false};
};

Registration registerScan(
    const Surfaces& scan,
    const Surfaces& map,
    const PointTree& map_tree,
    const Eigen::Isometry3d& guess,
    const MatchLimits& limits);

}  // namespace lance::perception
