// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "robot/arena.hpp"

#include <format>
#include <stdexcept>


namespace lance
{

const Arena& findArena(std::string_view name)
{
    for (const Arena& arena : ALL_ARENAS)
    {
        if (arena.name == name)
        {
            return arena;
        }
    }

    throw std::invalid_argument{std::format("there is no arena '{}'", name)};
}

}  // namespace lance
