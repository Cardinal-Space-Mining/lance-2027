// Cardinal Space Mining Club, LANCE 2027. MIT license.

#pragma once

#include "common/params.hpp"
#include "lidar/scan.hpp"


namespace lance::lidar
{

/* Dust in the air is closer and brighter than the ground ever is: at KSC none of
 * the ground came back with 0.8 of full scale (csm-dev notebook/2026-12-dust). */
struct DustParams
{
    bool is_on{true};
    double max_range_m{1.7};
    double min_intensity{0.8};

    void describe(ParamSet& set);
};

/* Sets FLAG_DUST. Reflectors are bright too, and stay. */
void markDust(Scan& scan, const DustParams& params);

}  // namespace lance::lidar
