// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "perception/terrain/hollows.hpp"

#include <algorithm>
#include <array>

#include "perception/terrain/ground_level.hpp"
#include "perception/terrain/terrain_grid.hpp"


namespace lance::perception
{

std::vector<int16_t> findHollowDepth(
    const std::vector<int16_t>& height_mm,
    size_t grid_width,
    int reach)
{
    const std::vector<int16_t> ground_mm = smoothHeights(height_mm, grid_width);
    std::vector<int16_t> depth_mm(height_mm.size(), 0);

    const auto width = static_cast<int>(grid_width);
    const auto num_rows = static_cast<int>(height_mm.size() / grid_width);

    /* The highest ground on the way. */
    const auto lookAlong = [&](int row, int column, int down, int right)
    {
        const int num_steps = down != 0 && right != 0 ? reach * 7 / 10 : reach;
        int16_t highest_mm = HEIGHT_UNKNOWN;

        for (int i = 0; i < num_steps; i++)
        {
            row += down;
            column += right;

            if (row < 0 || column < 0 || row >= num_rows || column >= width)
            {
                break;
            }

            highest_mm = std::max(highest_mm, ground_mm[row * width + column]);
        }

        return highest_mm;
    };

    for (size_t cell = 0; cell < ground_mm.size(); cell++)
    {
        if (ground_mm[cell] == HEIGHT_UNKNOWN)
        {
            continue;
        }

        const int row = static_cast<int>(cell) / width;
        const int column = static_cast<int>(cell) % width;
        std::array<int16_t, 8> sides_mm{
            lookAlong(row, column, -1, -1),
            lookAlong(row, column, -1, 0),
            lookAlong(row, column, -1, 1),
            lookAlong(row, column, 0, -1),
            lookAlong(row, column, 0, 1),
            lookAlong(row, column, 1, -1),
            lookAlong(row, column, 1, 0),
            lookAlong(row, column, 1, 1)};
        std::ranges::nth_element(sides_mm, sides_mm.begin() + 1);
        depth_mm[cell] =
            static_cast<int16_t>(std::max(sides_mm[1] - ground_mm[cell], 0));
    }

    return depth_mm;
}

}  // namespace lance::perception
