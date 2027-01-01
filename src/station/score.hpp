// Cardinal Space Mining Club, LANCE 2027. MIT license.

// The construction points of a run by the 2027 guidebook, sections 16.6 and
// 17.1. An estimate for the screen; the judges count.

#pragma once


namespace lance::station
{

struct RunTotals
{
    double berm_l{0.};
    double robot_mass_kg{0.};
    double energy_wh{0.};
    double bandwidth_mbps{0.};
    int num_arena_cameras{0};
    double dust_points{0.};  // design and operation, as the judges give them

    int dig_cycles{0};
    int dump_cycles{0};
    int travel_cycles{0};
    int autonomous_dig_cycles{0};
    int autonomous_dump_cycles{0};
    int autonomous_travel_cycles{0};
    bool is_fully_autonomous{false};

    int num_obstacle_contacts{0};
};

struct Points
{
    double mass{0.};
    double energy{0.};
    double bandwidth{0.};
    double autonomy{0.};
    double penalty{0.};
    double total{0.};
};

Points computePoints(const RunTotals& run);

}  // namespace lance::station
