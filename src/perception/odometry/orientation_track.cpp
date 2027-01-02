// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "perception/odometry/orientation_track.hpp"

#include <algorithm>


namespace lance::perception
{

void OrientationTrack::add(
    int64_t stamp_ns,
    const Eigen::Quaterniond& world_from_base)
{
    constexpr int64_t LENGTH_NS = 1'000'000'000;

    while (!this->samples.empty() && this->samples.back().stamp_ns >= stamp_ns)
    {
        this->samples.pop_back();
    }

    this->samples.push_back({stamp_ns, world_from_base});

    while (this->samples.front().stamp_ns < stamp_ns - LENGTH_NS)
    {
        this->samples.pop_front();
    }
}

std::optional<Eigen::Quaterniond> OrientationTrack::at(int64_t stamp_ns) const
{
    // A scan can begin before the first sample and end after the newest
    constexpr int64_t REACH_NS = 50'000'000;

    if (this->samples.size() < 2 ||
        stamp_ns < this->samples.front().stamp_ns - REACH_NS ||
        stamp_ns > this->samples.back().stamp_ns + REACH_NS)
    {
        return std::nullopt;
    }

    auto after = std::ranges::lower_bound(
        this->samples,
        stamp_ns,
        {},
        &Sample::stamp_ns);
    after =
        std::clamp(after, this->samples.begin() + 1, this->samples.end() - 1);
    const Sample& from = *(after - 1);
    const double share = static_cast<double>(stamp_ns - from.stamp_ns) /
                         static_cast<double>(after->stamp_ns - from.stamp_ns);
    return from.world_from_base.slerp(share, after->world_from_base);
}

}  // namespace lance::perception
