// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "perception/terrain/cells.hpp"


namespace lance::perception
{

std::vector<Cells> findPatches(const Marks& marks)
{
    std::vector<Cells> patches;
    Marks left = marks;

    for (uint32_t start = 0; start < left.is_marked.size(); start++)
    {
        if (!left[start])
        {
            continue;
        }

        left[start] = false;
        Cells patch{start};

        for (size_t i = 0; i < patch.size(); i++)
        {
            for (const uint32_t beside : cellsAround(patch[i], marks.width))
            {
                if (left[beside])
                {
                    left[beside] = false;
                    patch.push_back(beside);
                }
            }
        }

        patches.push_back(std::move(patch));
    }

    return patches;
}

void growPatch(Cells& patch, Marks& into, int num_times)
{
    for (const uint32_t cell : patch)
    {
        into[cell] = false;
    }

    size_t num_looked_at = 0;

    for (int i = 0; i < num_times; i++)
    {
        for (const size_t end = patch.size(); num_looked_at < end;
             num_looked_at++)
        {
            for (const uint32_t beside :
                 cellsAround(patch[num_looked_at], into.width))
            {
                if (into[beside])
                {
                    into[beside] = false;
                    patch.push_back(beside);
                }
            }
        }
    }
}

}  // namespace lance::perception
