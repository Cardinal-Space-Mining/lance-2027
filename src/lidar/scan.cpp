// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "lidar/scan.hpp"

#include <cmath>
#include <numbers>


namespace lance::lidar
{

namespace
{

// From multiscan-driver's multiscan_spec.hpp: elevation of each layer and the
// azimuth of its first beam, as the sensor reports them (rad)
constexpr std::array<float, NUM_LAYERS> ELEVATION_RAD{
    -0.390975f,
    -0.303366f,
    -0.218469f,
    -0.132131f,
    -0.048453f,
    0.034470f,
    0.117062f,
    0.219243f,
    0.294787f,
    0.375273f,
    0.458180f,
    0.544040f,
    0.634508f,
    0.731123f};
constexpr std::array<float, NUM_LAYERS> FIRST_AZIMUTH_RAD{
    2.961626f,
    2.774730f,
    2.715218f,
    3.222567f,
    2.724633f,
    2.785353f,
    2.958301f,
    6.099781f,
    5.912278f,
    5.841743f,
    0.103522f,
    5.817581f,
    5.873127f,
    6.094876f};

// Column 0 comes in the middle of the turn. Layers differ by under 0.25 ms,
// which is 0.1 mm at 0.45 m/s: one value for all.
constexpr double FIRST_COLUMN_TIME_S = 0.0209;
constexpr double COLUMN_TIME_S = TURN_TIME_S / NUM_COLUMNS;

std::array<Eigen::Vector3f, NUM_BEAMS> computeDirections()
{
    constexpr float STEP_RAD =
        std::numbers::pi_v<float> * 2.f / static_cast<float>(NUM_COLUMNS);
    std::array<Eigen::Vector3f, NUM_BEAMS> directions;
    for (size_t beam = 0; beam < NUM_BEAMS; beam++)
    {
        const size_t layer = beam / NUM_COLUMNS;
        const float azimuth = FIRST_AZIMUTH_RAD[layer] +
                              static_cast<float>(beam % NUM_COLUMNS) * STEP_RAD;
        const float elevation = ELEVATION_RAD[layer];
        directions[beam] = {
            std::cos(elevation) * std::cos(azimuth),
            std::cos(elevation) * std::sin(azimuth),
            std::sin(elevation)};
    }

    return directions;
}

}  // namespace


const Eigen::Vector3f& beamDirection(size_t beam)
{
    static const std::array<Eigen::Vector3f, NUM_BEAMS> DIRECTIONS =
        computeDirections();
    return DIRECTIONS[beam];
}

double beamTimeS(size_t beam)
{
    const double time_s =
        FIRST_COLUMN_TIME_S +
        static_cast<double>(beam % NUM_COLUMNS) * COLUMN_TIME_S;
    return time_s < TURN_TIME_S ? time_s : time_s - TURN_TIME_S;
}

}  // namespace lance::lidar
