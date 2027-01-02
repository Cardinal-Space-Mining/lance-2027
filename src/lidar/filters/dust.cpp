// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "lidar/filters/dust.hpp"


namespace lance::lidar
{

void DustParams::describe(ParamSet& set)
{
    set.add("is_on", this->is_on, "Mark what looks like dust in the air");
    set.add(
        "max_range_m",
        this->max_range_m,
        0.,
        5.,
        "Nothing farther away counts as dust");
    set.add(
        "min_intensity",
        this->min_intensity,
        0.,
        1.,
        "Dust is brighter than this share of full scale");
}

void markDust(Scan& scan, const DustParams& params)
{
    if (!params.is_on)
    {
        return;
    }

    for (size_t beam = 0; beam < NUM_BEAMS; beam++)
    {
        const bool is_close = scan.range_mm[beam] > 0 &&
                              scan.range_mm[beam] < params.max_range_m * 1e3;
        const bool is_bright =
            scan.intensity[beam] > params.min_intensity * 65535.;
        if (is_close && is_bright && !(scan.flags[beam] & FLAG_REFLECTOR))
        {
            scan.flags[beam] |= FLAG_DUST;
        }
    }
}

}  // namespace lance::lidar
