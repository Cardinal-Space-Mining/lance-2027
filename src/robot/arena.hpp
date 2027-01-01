// Cardinal Space Mining Club, LANCE 2027. MIT license.

// The arenas, as facts. Coordinates as the guidebook draws them: origin in the
// start corner, x along the long side.
//
// Autonomy may use the zones to know where to dig and dump. It may not use the
// walls or the column to find out where it is (guidebook 16.3.2): `alignment`
// only ever sees the reflective boards on the start frame.

#pragma once

#include <array>
#include <string_view>


namespace lance
{

struct Zone
{
    double min_x_m;
    double min_y_m;
    double max_x_m;
    double max_y_m;

    constexpr bool contains(double x_m, double y_m) const
    {
        return x_m >= this->min_x_m && x_m <= this->max_x_m &&
               y_m >= this->min_y_m && y_m <= this->max_y_m;
    }
};

struct Arena
{
    std::string_view name;
    Zone whole;
    Zone excavation;
    Zone construction;
    Zone berm;  // the target box that counts
};

// clang-format off
inline constexpr std::array<Arena, 3> ALL_ARENAS{{
    {.name = "ksc",
        .whole{0.00, 0.00, 6.88, 5.00},
        .excavation{0.00, 0.00, 2.50, 5.00},
        .construction{4.00, 0.00, 6.88, 1.50},
        .berm{4.12, 0.29, 6.32, 1.19}},
    {.name = "ucf_right",
        .whole{0.00, 0.00, 4.57, 8.14},
        .excavation{0.00, 0.00, 4.57, 4.00},
        .construction{2.57, 5.54, 4.57, 8.14},
        .berm{3.12, 6.09, 4.02, 7.59}},
    {.name = "ucf_left",
        .whole{0.00, 0.00, 8.14, 4.57},
        .excavation{0.00, 0.00, 4.00, 4.57},
        .construction{5.54, 2.57, 8.14, 4.57},
        .berm{6.09, 3.12, 7.59, 4.02}},
}};
// clang-format on

/* Throws if there is no such arena. */
const Arena& findArena(std::string_view name);

}  // namespace lance
