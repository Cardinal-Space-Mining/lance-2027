// Cardinal Space Mining Club, LANCE 2027. MIT license.

// The points of a run, for eval/simulate.py: station/score.hpp from the command
// line. All cycles count as autonomous, as in a simulated mission.
//
//   score berm_l=30 robot_mass_kg=61 energy_wh=40 bandwidth_mbps=0.7 cycles=3
//         obstacle_contacts=0

#include <cstdio>
#include <iostream>
#include <map>
#include <string>

#include "station/score.hpp"


int main(int argc, char** argv)
{
    std::map<std::string, double> given;

    for (int i = 1; i < argc; i++)
    {
        const std::string word = argv[i];
        const size_t separator = word.find('=');
        if (separator == std::string::npos)
        {
            std::fprintf(stderr, "%s: should be name=value\n", argv[i]);
            return 2;
        }

        given[word.substr(0, separator)] =
            std::stod(word.substr(separator + 1));
    }

    const int cycles = static_cast<int>(given["cycles"]);
    const lance::station::Points points = lance::station::computePoints({
        .berm_l = given["berm_l"],
        .robot_mass_kg = given["robot_mass_kg"],
        .energy_wh = given["energy_wh"],
        .bandwidth_mbps = given["bandwidth_mbps"],
        .dig_cycles = cycles,
        .dump_cycles = cycles,
        .travel_cycles = cycles,
        .autonomous_dig_cycles = cycles,
        .autonomous_dump_cycles = cycles,
        .autonomous_travel_cycles = cycles,
        .is_fully_autonomous = true,
        .num_obstacle_contacts = static_cast<int>(given["obstacle_contacts"]),
    });

    std::cout << "{\"mass\": " << points.mass
              << ", \"energy\": " << points.energy
              << ", \"bandwidth\": " << points.bandwidth
              << ", \"autonomy\": " << points.autonomy
              << ", \"penalty\": " << points.penalty
              << ", \"total\": " << points.total << "}\n";
    return 0;
}
