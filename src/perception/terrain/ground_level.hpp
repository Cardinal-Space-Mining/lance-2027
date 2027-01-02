// Cardinal Space Mining Club, LANCE 2027. MIT license.

// What the heights of single cells say about the ground. Its level is how high it
// would be without what stands on it or was dug into it: the median height of
// what was seen around a place. Brandon's rule, of the hands-free program.

#pragma once

#include <cstdint>
#include <vector>


namespace lance::perception
{

/* The mean with those around it, which takes out the LiDAR's noise. */
std::vector<int16_t> smoothHeights(
    const std::vector<int16_t>& height_mm,
    size_t grid_width);

/* For cells as in TerrainGrid::height_mm, over squares of 2 x reach + 1 cells, and
 * for ground up to 4 m above and below `around_mm`.
 * HEIGHT_UNKNOWN where less than `min_known` cells of the square were seen, and
 * in the outermost cells. */
std::vector<int16_t> findGroundLevel(
    const std::vector<int16_t>& height_mm,
    size_t grid_width,
    int16_t around_mm,
    int reach,
    int min_known);

}  // namespace lance::perception
