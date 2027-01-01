// Cardinal Space Mining Club, LANCE 2027. MIT license.

// One turn of the multiScan136, and the only code that knows its geometry.
//
// A scan is an image: 14 layers x 360 columns of distances. Every beam always
// points the same way and comes at the same moment of the turn, column 0 first,
// so nothing but the distance has to be stored, sent or recorded. Checked on KSC
// 2026 run 1 and on raw telegrams: directions never change, and the 1 degree
// grid is met to 0.2 mrad.
//
// The two fine layers (0.125 degrees) are switched off in the sensor.

#pragma once

#include <array>
#include <cstdint>

#include <Eigen/Core>


namespace lance::lidar
{

inline constexpr size_t NUM_LAYERS = 14;
inline constexpr size_t NUM_COLUMNS = 360;
inline constexpr size_t NUM_BEAMS = NUM_LAYERS * NUM_COLUMNS;
inline constexpr double TURN_TIME_S = 0.05;

inline constexpr uint8_t FLAG_REFLECTOR = 1;
inline constexpr uint8_t FLAG_GHOST = 2;
inline constexpr uint8_t FLAG_DUST = 4;

struct Scan
{
    int64_t stamp_ns{0};                         // of the first beam
    std::array<uint16_t, NUM_BEAMS> range_mm{};  // 0: no return
    std::array<uint16_t, NUM_BEAMS> intensity{};
    std::array<uint8_t, NUM_BEAMS> flags{};

    /* A return that is there and not taken for a ghost or dust. */
    bool isSolid(size_t beam) const
    {
        return this->range_mm[beam] > 0 &&
               !(this->flags[beam] & (FLAG_GHOST | FLAG_DUST));
    }
};

/* Where a layer points: every beam's elevation, and the azimuth of column 0. */
struct LayerDirection
{
    float elevation_rad;
    float first_azimuth_rad;
};
const LayerDirection& layerDirection(size_t layer);

/* Unit vector of a beam, in the sensor's frame. */
const Eigen::Vector3f& beamDirection(size_t beam);

/* How long after the scan's stamp a beam was fired. */
double beamTimeS(size_t beam);

inline Eigen::Vector3f pointOf(const Scan& scan, size_t beam)
{
    return beamDirection(beam) *
           (static_cast<float>(scan.range_mm[beam]) * 0.001f);
}

}  // namespace lance::lidar
