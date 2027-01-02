// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Hollows of any shape: places from where the ground goes up in every direction.
// It needs all sides, so a slope is none, and neither is the foot of a heap.

#pragma once

#include <cstdint>
#include <vector>


namespace lance::perception
{

/* How far below the lowest of its sides each cell lies, looking `reach` cells in
 * eight directions. One side may be open: the LiDAR often misses part of a rim,
 * and craters overlap. 0 where the height is unknown. */
std::vector<int16_t> findHollowDepth(
    const std::vector<int16_t>& height_mm,
    size_t grid_width,
    int reach);

}  // namespace lance::perception
