// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Finds the two reflective boards at the start in one scan. They stand in the
// arena's corner, one along each wall, and the map begins where they meet.
//
// People put them up. At KSC in 2026 they leaned by 3 degrees, so level never comes from
// them: only the corner's place and its heading.

#pragma once

#include <optional>

#include <Eigen/Core>

#include "perception/odometry/surfaces.hpp"


namespace lance::perception
{

/* The map's origin, and which way its x axis points. */
struct Corner
{
    Eigen::Vector3d place;
    double heading_rad;
};

/* In a level frame, with the floor at ground_m. Nothing but reflections may come
 * in here: finding the place by the walls is forbidden (guidebook 16.3.2). */
std::optional<Corner> findBoards(const Points& reflections, double ground_m);

}  // namespace lance::perception
