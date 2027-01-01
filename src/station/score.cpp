// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "station/score.hpp"

#include <algorithm>


namespace lance::station
{

namespace
{

constexpr double RUN_MINUTES = 15.;
constexpr double FULL_BERM_CM3 = 25000.;

double share(int part, int whole)
{
    return whole > 0 ? static_cast<double>(part) / whole : 0.;
}

double autonomyPoints(const RunTotals& run)
{
    if (run.is_fully_autonomous && run.autonomous_dump_cycles >= 2)
    {
        return 1400.;
    }

    const double dig = share(run.autonomous_dig_cycles, run.dig_cycles);
    const double dump = share(run.autonomous_dump_cycles, run.dump_cycles);
    const double travel =
        share(run.autonomous_travel_cycles, run.travel_cycles);
    if (dig >= 1. && dump >= 1. && travel >= 1.)
    {
        return 1000.;
    }

    return dig * 200. + dump * 100. + travel * 500.;
}

}  // namespace


Points computePoints(const RunTotals& run)
{
    Points points;
    const double berm_cm3 = run.berm_l * 1000.;
    if (berm_cm3 <= 0.)
    {
        return points;  // no berm, no points at all
    }

    const double cm3_per_minute = berm_cm3 / RUN_MINUTES;

    if (run.robot_mass_kg > 0.)
    {
        points.mass = 4.4 * cm3_per_minute / run.robot_mass_kg;
    }
    if (run.energy_wh > 0.)
    {
        points.energy = 1.5 * cm3_per_minute / run.energy_wh;
    }

    const double mbps = run.bandwidth_mbps + 0.5 * run.num_arena_cameras;
    points.bandwidth = mbps > 4. ? 0. : 120. - 30. * mbps;
    points.autonomy =
        autonomyPoints(run) * std::min(1., berm_cm3 / FULL_BERM_CM3);

    if (run.num_obstacle_contacts > 0)
    {
        points.penalty =
            -std::min(100., 50. + 25. * (run.num_obstacle_contacts - 1));
    }

    points.total = points.mass + points.energy + points.bandwidth +
                   points.autonomy + points.penalty + run.dust_points;
    return points;
}

}  // namespace lance::station
