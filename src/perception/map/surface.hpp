// Cardinal Space Mining Club, LANCE 2027. MIT license.

// The map as seen from above, for displays: one height per column of cells, and
// only what changed. The whole map would be a hundred times as much.

#pragma once

#include <cstdint>
#include <unordered_map>
#include <vector>

#include "perception/map/sparse_map.hpp"


namespace lance::perception
{

struct SurfaceColumn
{
    int16_t x{0};  // in cells
    int16_t y{0};
    int16_t height_mm{0};  // HEIGHT_UNKNOWN: nothing there any more
    uint8_t num_hits{0};
};
using SurfaceColumns = std::vector<SurfaceColumn>;

class SurfaceWatch
{
public:
    /* cell_m: of the map that it will watch. */
    explicit SurfaceWatch(double cell_m) : cell_m{static_cast<float>(cell_m)} {}

public:
    /* What changed or was hit again since the last call, within reach of the
     * robot: further away the map doesn't change. */
    SurfaceColumns changes(const SparseMap& map, const Eigen::Vector3f& robot);
    /* Every column that there is. */
    SurfaceColumns all(const SparseMap& map);

protected:
    struct Known
    {
        int16_t height_mm;
        uint32_t num_hits;
        uint32_t round;  // when it was last there
    };
    /* A point of the map, by its column. */
    struct Entry
    {
        uint32_t column;
        float z_m;
        uint32_t num_hits;
    };

    static uint32_t keyOf(int x, int y);
    static SurfaceColumn toColumn(uint32_t key, const Known& known);

    SurfaceColumns compare(
        const VoxelGrid::Box& box,
        std::vector<Entry>& points);
    static Known topOf(const Entry*& next, const Entry* end);

protected:
    const float cell_m;
    std::unordered_map<uint32_t, Known> columns;
    uint32_t round{0};
};

}  // namespace lance::perception
