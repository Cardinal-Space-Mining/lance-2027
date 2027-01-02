// Cardinal Space Mining Club, LANCE 2027. MIT license.

#pragma once

#include <cstdint>
#include <deque>
#include <optional>

#include <Eigen/Geometry>


namespace lance::perception
{

/* Which way the robot was facing over the last second, from the IMU. */
class OrientationTrack
{
public:
    void add(int64_t stamp_ns, const Eigen::Quaterniond& world_from_base);
    /* Between two samples, or a little before the first or after the last one, at
     * the rate it had there. Nothing where the track doesn't reach. */
    std::optional<Eigen::Quaterniond> at(int64_t stamp_ns) const;
    /* Whether samples kept coming since then. */
    bool isUnbrokenSince(int64_t stamp_ns) const;

protected:
    struct Sample
    {
        int64_t stamp_ns;
        Eigen::Quaterniond world_from_base;
    };
    std::deque<Sample> samples;  // oldest first
    int64_t unbroken_since_ns{0};
};

}  // namespace lance::perception
