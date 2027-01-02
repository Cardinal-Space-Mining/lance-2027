// Cardinal Space Mining Club, LANCE 2027. MIT license.

// One scan's beams, to be looked up by direction. A table over azimuth and the
// sine of the elevation lists every beam in all cells that are close to it, so
// that finding those around a direction takes a single look.

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <span>
#include <vector>

#include <Eigen/Core>


namespace lance::perception
{

struct Beam
{
    Eigen::Vector3f direction;
    float length_m;
};

class BeamIndex
{
public:
    /* How far from a direction near() looks. */
    explicit BeamIndex(float radius_rad);

public:
    void rebuild(std::vector<Beam> beams);

    /* Every beam within the radius, and some a little further away. */
    std::span<const Beam> near(const Eigen::Vector3f& direction) const;
    /* The next beam straight below, or nullptr if none is within an angle. */
    const Beam* nextBelow(const Eigen::Vector3f& direction, float max_angle_rad)
        const;

protected:
    struct Entry
    {
        uint32_t cell;
        uint32_t beam;
    };

    struct SectorBeam
    {
        float sin_elevation;
        uint32_t beam;
    };

    static constexpr int NUM_SECTORS = 360;
    // azimuthOf() of a full turn
    static constexpr float FULL_TURN = 8.f;

protected:
    static float azimuthOf(const Eigen::Vector3f& direction);
    static size_t sectorOf(float azimuth);

    int rowOf(float sin_elevation) const;
    int columnOf(float azimuth) const;
    float azimuthReach(float sin_elevation) const;
    void insert(uint32_t beam);
    void sortByCell();

protected:
    const float radius_rad;
    const int num_rows;
    const int num_columns;

    std::vector<Beam> beams;

    // Copies of the beams close to each cell, one cell after the other, and
    // where those of each begin. One more says where the last ones end.
    std::vector<Beam> beams_by_cell;
    std::vector<uint32_t> first_beams;
    std::vector<Entry> entries;

    // The beams of each degree of azimuth, from the lowest to the highest
    std::array<std::vector<SectorBeam>, NUM_SECTORS> sectors;
};


// --- Called for every point of the map in every scan ------------------------

inline std::span<const Beam> BeamIndex::near(
    const Eigen::Vector3f& direction) const
{
    const auto columns = static_cast<float>(this->num_columns);
    const int column = std::min(
        static_cast<int>(azimuthOf(direction) * (columns / FULL_TURN)),
        this->num_columns - 1);
    const int cell = this->rowOf(direction.z()) * this->num_columns + column;
    const uint32_t first = this->first_beams[cell];

    return std::span{this->beams_by_cell}.subspan(
        first,
        this->first_beams[cell + 1] - first);
}

/* Walks around a square instead of a circle, by 1 per half side: grows with the
 * angle by 1 to 2 per radian, and takes a fraction of the arctangent's time. */
inline float BeamIndex::azimuthOf(const Eigen::Vector3f& direction)
{
    const float x = direction.x();
    const float y = direction.y();
    if (x == 0.f && y == 0.f)
    {
        return 0.f;
    }

    // No processor can guess which side it is, so this selects: no branches
    const bool faces_x = std::abs(x) >= std::abs(y);
    const float across = faces_x ? y : -x;
    const float ahead = faces_x ? x : y;
    const float side = (faces_x ? 1.f : 3.f) + (ahead > 0.f ? 0.f : 4.f);
    return side + across / ahead;
}

inline int BeamIndex::rowOf(float sin_elevation) const
{
    const auto rows = static_cast<float>(this->num_rows);
    return std::clamp(
        static_cast<int>((sin_elevation + 1.f) * 0.5f * rows),
        0,
        this->num_rows - 1);
}

/* Negative and too large ones are a turn further. */
inline int BeamIndex::columnOf(float azimuth) const
{
    const auto columns = static_cast<float>(this->num_columns);
    return static_cast<int>(std::floor(azimuth * (columns / FULL_TURN)));
}

}  // namespace lance::perception
