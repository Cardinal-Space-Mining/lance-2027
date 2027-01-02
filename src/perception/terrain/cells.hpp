// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Marks on a grid of cells, and what belongs together in them. The outermost
// cells are never marked, so every marked one has eight around it.

#pragma once

#include <array>
#include <cstdint>
#include <vector>


namespace lance::perception
{

using Cells = std::vector<uint32_t>;

struct Marks
{
    size_t width{0};
    std::vector<uint8_t> is_marked;

    Marks() = default;
    Marks(size_t width, size_t num_cells) :
        width{width},
        is_marked(num_cells, 0)
    {
    }

    uint8_t& operator[](size_t cell) { return this->is_marked[cell]; }
    uint8_t operator[](size_t cell) const { return this->is_marked[cell]; }
};

/* Those around a cell, without it. */
inline std::array<uint32_t, 8> cellsAround(uint32_t cell, size_t grid_width)
{
    const auto width = static_cast<uint32_t>(grid_width);
    return {
        cell - width - 1,
        cell - width,
        cell - width + 1,
        cell - 1,
        cell + 1,
        cell + width - 1,
        cell + width,
        cell + width + 1};
}

/* Marked cells that touch, also by a corner. */
std::vector<Cells> findPatches(const Marks& marks);

/* Adds the cells around the patch that are marked in `into`, and those around
 * them, `num_times`. What it takes isn't marked there any more. */
void growPatch(Cells& patch, Marks& into, int num_times);

}  // namespace lance::perception
