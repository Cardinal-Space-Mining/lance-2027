// Cardinal Space Mining Club, LANCE 2027. MIT license.

// The ground as a grid: the one thing perception tells autonomy, and what the
// judges see. Everything that finds obstacles writes into it; the planner reads
// nothing else.

#pragma once

#include <cstdint>
#include <limits>
#include <vector>

#include <Eigen/Core>


namespace lance::perception
{

inline constexpr int16_t HEIGHT_UNKNOWN = std::numeric_limits<int16_t>::min();
inline constexpr uint8_t COST_FREE = 0;
inline constexpr uint8_t COST_BLOCKED = 254;
inline constexpr uint8_t COST_UNKNOWN = 255;

inline constexpr uint8_t KIND_ROCK = 1;
inline constexpr uint8_t KIND_CRATER = 2;
inline constexpr uint8_t KIND_STEEP = 4;
inline constexpr uint8_t KIND_LEARNED = 8;
inline constexpr uint8_t KIND_OWN = 16;
inline constexpr uint8_t KIND_STEP_UP = 32;
inline constexpr uint8_t KIND_STEP_DOWN = 64;

/* Row by row, as in TerrainGrid.msg, which says what the numbers mean. */
struct TerrainGrid
{
    int64_t stamp_ns{0};  // of the newest scan in it
    double resolution_m{0.05};
    Eigen::Vector2d origin_m{0., 0.};  // the corner with the lowest x and y
    Eigen::Vector2i size{0, 0};        // columns along x, rows along y

    std::vector<int16_t> height_mm;
    std::vector<uint8_t> num_hits;
    std::vector<uint8_t> cost;
    std::vector<uint8_t> kind;

    size_t numCells() const { return static_cast<size_t>(this->size.prod()); }

    void resize(const Eigen::Vector2i& size)
    {
        this->size = size;
        this->height_mm.assign(this->numCells(), HEIGHT_UNKNOWN);
        this->num_hits.assign(this->numCells(), 0);
        this->cost.assign(this->numCells(), COST_UNKNOWN);
        this->kind.assign(this->numCells(), 0);
    }

    /* Index of the cell at a place, or -1 outside. */
    int64_t cellAt(const Eigen::Vector2d& place_m) const
    {
        const Eigen::Array2d at =
            (place_m - this->origin_m) / this->resolution_m;
        const bool is_inside =
            (at >= 0.).all() && (at < this->size.array().cast<double>()).all();
        return is_inside ? static_cast<int64_t>(at.y()) * this->size.x() +
                               static_cast<int64_t>(at.x())
                         : -1;
    }

    Eigen::Vector2d middleOf(size_t cell) const
    {
        const auto width = static_cast<size_t>(this->size.x());
        const Eigen::Vector2d at{
            static_cast<double>(cell % width),
            static_cast<double>(cell / width)};
        return this->origin_m +
               (at + Eigen::Vector2d::Constant(0.5)) * this->resolution_m;
    }
};

}  // namespace lance::perception
