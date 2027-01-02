// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "perception/terrain/ground_level.hpp"

#include <algorithm>
#include <array>

#include "perception/terrain/cells.hpp"
#include "perception/terrain/terrain_grid.hpp"


namespace lance::perception
{

namespace
{

/* The heights in a square, sorted into steps, and where their middle is. Moving
 * the square by a cell changes few of them, and the middle hardly at all
 * (Huang et al., A Fast Two-Dimensional Median Filtering Algorithm, 1979). */
class SlidingMedian
{
public:
    void add(int16_t height_mm) { this->count(height_mm, 1); }
    void remove(int16_t height_mm) { this->count(height_mm, -1); }

    int size() const { return this->num_all; }

    int16_t median()
    {
        const int half = this->num_all / 2;

        while (this->num_below > half)
        {
            this->middle--;
            this->num_below -= this->counts[this->middle];
        }

        while (this->num_below + this->counts[this->middle] <= half)
        {
            this->num_below += this->counts[this->middle];
            this->middle++;
        }

        return static_cast<int16_t>(
            LOWEST_MM + this->middle * STEP_MM + STEP_MM / 2);
    }

protected:
    void count(int16_t height_mm, int change)
    {
        if (height_mm == HEIGHT_UNKNOWN)
        {
            return;
        }

        const int step =
            std::clamp((height_mm - LOWEST_MM) / STEP_MM, 0, NUM_STEPS - 1);
        this->counts[step] += change;
        this->num_all += change;
        this->num_below += step < this->middle ? change : 0;
    }

protected:
    static constexpr int STEP_MM = 4;
    static constexpr int NUM_STEPS = 1024;
    static constexpr int LOWEST_MM = -NUM_STEPS * STEP_MM / 2;

    std::array<int, NUM_STEPS> counts{};
    int num_all{0};
    int num_below{0};  // the middle step
    int middle{NUM_STEPS / 2};
};

}  // namespace


std::vector<int16_t> smoothHeights(
    const std::vector<int16_t>& height_mm,
    size_t grid_width)
{
    std::vector<int16_t> mean_mm = height_mm;

    for (uint32_t cell = 0; cell < height_mm.size(); cell++)
    {
        if (height_mm[cell] == HEIGHT_UNKNOWN)
        {
            continue;
        }

        int sum_mm = height_mm[cell];
        int num_known = 1;

        for (const uint32_t beside : cellsAround(cell, grid_width))
        {
            if (height_mm[beside] != HEIGHT_UNKNOWN)
            {
                sum_mm += height_mm[beside];
                num_known++;
            }
        }

        mean_mm[cell] = static_cast<int16_t>(sum_mm / num_known);
    }

    return mean_mm;
}

std::vector<int16_t> findGroundLevel(
    const std::vector<int16_t>& height_mm,
    size_t grid_width,
    int reach,
    int min_known)
{
    const auto width = static_cast<int>(grid_width);
    const auto num_rows = static_cast<int>(height_mm.size() / grid_width);
    std::vector<int16_t> level_mm(height_mm.size(), HEIGHT_UNKNOWN);

    for (int row = 1; row < num_rows - 1; row++)
    {
        const int first_row = std::max(row - reach, 0);
        const int last_row = std::min(row + reach, num_rows - 1);
        SlidingMedian around;

        const auto forColumn = [&](int column, auto&& change)
        {
            for (int k = first_row; k <= last_row; k++)
            {
                change(height_mm[k * width + column]);
            }
        };

        for (int column = -reach; column < width; column++)
        {
            if (column + reach < width)
            {
                forColumn(
                    column + reach,
                    [&](int16_t height) { around.add(height); });
            }

            if (column - reach - 1 >= 0)
            {
                forColumn(
                    column - reach - 1,
                    [&](int16_t height) { around.remove(height); });
            }

            const bool is_edge = column < 1 || column >= width - 1;
            if (!is_edge && around.size() >= min_known)
            {
                level_mm[row * width + column] = around.median();
            }
        }
    }

    return level_mm;
}

}  // namespace lance::perception
