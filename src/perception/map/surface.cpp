// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "perception/map/surface.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "perception/terrain/terrain_grid.hpp"


namespace lance::perception
{

using Eigen::Vector3f;


SurfaceColumns SurfaceWatch::changes(
    const SparseMap& map,
    const Vector3f& robot)
{
    constexpr float REACH_M = 5.f;

    const Vector3f reach{REACH_M, REACH_M, std::numeric_limits<float>::max()};
    const VoxelGrid::Box box{robot - reach, robot + reach};
    std::vector<Entry> points;
    map.forEach(
        [&points, &box](const Voxel& voxel)
        {
            if (box.contains(voxel.point))
            {
                points.push_back(
                    {keyOf(voxel.cell.x(), voxel.cell.y()),
                     voxel.point.z(),
                     voxel.num_hits});
            }
        });

    return this->compare(box, points);
}

SurfaceColumns SurfaceWatch::all(const SparseMap& map)
{
    std::vector<Entry> points;
    points.reserve(map.numPoints());
    map.forEach(
        [&points](const Voxel& voxel)
        {
            points.push_back(
                {keyOf(voxel.cell.x(), voxel.cell.y()),
                 voxel.point.z(),
                 voxel.num_hits});
        });

    const Vector3f far = Vector3f::Constant(std::numeric_limits<float>::max());
    this->compare({-far, far}, points);

    SurfaceColumns found;
    found.reserve(this->columns.size());

    for (const auto& [key, known] : this->columns)
    {
        found.push_back(toColumn(key, known));
    }

    return found;
}

uint32_t SurfaceWatch::keyOf(int x, int y)
{
    return static_cast<uint32_t>(static_cast<uint16_t>(x)) << 16 |
           static_cast<uint16_t>(y);
}

SurfaceColumn SurfaceWatch::toColumn(uint32_t key, const Known& known)
{
    return {
        static_cast<int16_t>(key >> 16),
        static_cast<int16_t>(key & 0xffff),
        known.height_mm,
        static_cast<uint8_t>(std::min(known.num_hits, 255u))};
}

/* The points in the box, against what was there. */
SurfaceColumns SurfaceWatch::compare(
    const VoxelGrid::Box& box,
    std::vector<Entry>& points)
{
    std::ranges::sort(
        points,
        [](const Entry& a, const Entry& b)
        { return a.column != b.column ? a.column < b.column : a.z_m < b.z_m; });

    SurfaceColumns changed;
    this->round++;

    const Entry* next = points.data();
    const Entry* const end = next + points.size();

    while (next != end)
    {
        const uint32_t key = next->column;
        const Known top = topOf(next, end);
        const auto [entry, is_new] = this->columns.try_emplace(key, top);
        Known& known = entry->second;

        if (is_new || known.height_mm != top.height_mm ||
            known.num_hits != top.num_hits)
        {
            known = top;
            changed.push_back(toColumn(key, known));
        }

        known.round = this->round;
    }

    // What was in the box and isn't any more
    const auto is_gone = [&](const auto& entry)
    {
        const SurfaceColumn column = toColumn(entry.first, entry.second);
        const Vector3f middle{
            (static_cast<float>(column.x) + 0.5f) * this->cell_m,
            (static_cast<float>(column.y) + 0.5f) * this->cell_m,
            box.center().z()};
        return entry.second.round != this->round && box.contains(middle);
    };
    std::erase_if(
        this->columns,
        [&](const auto& entry)
        {
            if (!is_gone(entry))
            {
                return false;
            }

            SurfaceColumn column = toColumn(entry.first, entry.second);
            column.height_mm = HEIGHT_UNKNOWN;
            changed.push_back(column);
            return true;
        });

    return changed;
}

/* The top of what stands on the ground in a column, without what hangs over it. */
SurfaceWatch::Known SurfaceWatch::topOf(const Entry*& next, const Entry* end)
{
    constexpr float LARGEST_GAP_M = 0.15f;

    const uint32_t key = next->column;
    float top_m = next->z_m;
    uint32_t num_hits = 0;
    bool is_over = false;

    for (; next != end && next->column == key; next++)
    {
        is_over = is_over || next->z_m - top_m > LARGEST_GAP_M;

        if (!is_over)
        {
            top_m = next->z_m;
            num_hits += next->num_hits;
        }
    }

    const float height_mm = std::clamp(top_m * 1e3f, -32000.f, 32000.f);
    return {static_cast<int16_t>(std::lround(height_mm)), num_hits, 0};
}

}  // namespace lance::perception
