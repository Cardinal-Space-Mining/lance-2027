// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "lidar/scan.hpp"

#include <cmath>
#include <numbers>


namespace lance::lidar
{

namespace
{

// As the sensor reports them in every telegram
constexpr std::array<LayerDirection, NUM_LAYERS> LAYERS{
    {
     {-0.390975f, 2.961626f},
     {-0.303366f, 2.774730f},
     {-0.218469f, 2.715218f},
     {-0.132131f, 3.222567f},
     {-0.048453f, 2.724633f},
     {0.034470f, 2.785353f},
     {0.117062f, 2.958301f},
     {0.219243f, 6.099781f},
     {0.294787f, 5.912278f},
     {0.375273f, 5.841743f},
     {0.458180f, 0.103522f},
     {0.544040f, 5.817581f},
     {0.634508f, 5.873127f},
     {0.731123f, 6.094876f},
     }
};

std::array<Eigen::Vector3f, NUM_BEAMS> computeDirections()
{
    constexpr float STEP_RAD =
        std::numbers::pi_v<float> * 2.f / static_cast<float>(NUM_COLUMNS);
    std::array<Eigen::Vector3f, NUM_BEAMS> directions;
    for (size_t beam = 0; beam < NUM_BEAMS; beam++)
    {
        const LayerDirection& layer = LAYERS[beam / NUM_COLUMNS];
        const float azimuth = layer.first_azimuth_rad +
                              static_cast<float>(beam % NUM_COLUMNS) * STEP_RAD;
        const float elevation = layer.elevation_rad;
        directions[beam] = {
            std::cos(elevation) * std::cos(azimuth),
            std::cos(elevation) * std::sin(azimuth),
            std::sin(elevation)};
    }

    return directions;
}

}  // namespace


const LayerDirection& layerDirection(size_t layer) { return LAYERS[layer]; }

const Eigen::Vector3f& beamDirection(size_t beam)
{
    static const std::array<Eigen::Vector3f, NUM_BEAMS> DIRECTIONS =
        computeDirections();
    return DIRECTIONS[beam];
}

double beamTimeS(size_t beam)
{
    // Layers differ by under 0.1 ms, which is 0.05 mm at 0.45 m/s
    constexpr double COLUMN_TIME_S = TURN_TIME_S / NUM_COLUMNS;
    return static_cast<double>(beam % NUM_COLUMNS) * COLUMN_TIME_S;
}

}  // namespace lance::lidar
