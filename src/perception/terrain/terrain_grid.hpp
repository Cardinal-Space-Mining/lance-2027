// Cardinal Space Mining Club, LANCE 2027. MIT license.

// The ground as a grid: the one thing perception tells autonomy, and what the
// judges see. Everything that finds obstacles writes into it; the planner reads
// nothing else.

#pragma once

#include <cstdint>
#include <limits>
#include <vector>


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
    double origin_x_m{0.};
    double origin_y_m{0.};
    size_t width{0};
    size_t height{0};

    std::vector<int16_t> height_mm;
    std::vector<uint8_t> num_hits;
    std::vector<uint8_t> cost;
    std::vector<uint8_t> kind;

    void resize(size_t width, size_t height)
    {
        this->width = width;
        this->height = height;
        this->height_mm.assign(width * height, HEIGHT_UNKNOWN);
        this->num_hits.assign(width * height, 0);
        this->cost.assign(width * height, COST_UNKNOWN);
        this->kind.assign(width * height, 0);
    }

    /* Index of the cell at a place, or -1 outside. */
    int64_t cellAt(double x_m, double y_m) const
    {
        const double column = (x_m - this->origin_x_m) / this->resolution_m;
        const double row = (y_m - this->origin_y_m) / this->resolution_m;
        if (column < 0. || row < 0. ||
            column >= static_cast<double>(this->width) ||
            row >= static_cast<double>(this->height))
        {
            return -1;
        }

        return static_cast<int64_t>(row) * static_cast<int64_t>(this->width) +
               static_cast<int64_t>(column);
    }
};

}  // namespace lance::perception
