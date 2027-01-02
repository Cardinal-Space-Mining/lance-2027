// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "lidar/sick/imu/imu_timing.hpp"

#include <algorithm>
#include <cmath>
#include <vector>


namespace lance::lidar::sick
{

ImuTiming::ImuTiming(double arrival_delay_ms) :
    arrival_delay_ns{std::llround(arrival_delay_ms * 1e6)}
{
}

uint64_t ImuTiming::momentNs(
    uint64_t telegram_time_us,
    uint64_t receive_time_ns)
{
    const int64_t telegram_time_ns =
        static_cast<int64_t>(telegram_time_us * 1000);
    this->differences_ns.push_back(
        static_cast<int64_t>(receive_time_ns) - telegram_time_ns);
    if (this->differences_ns.size() > WINDOW_SAMPLES)
    {
        this->differences_ns.pop_front();
    }

    return static_cast<uint64_t>(
        telegram_time_ns + this->usualDifferenceNs() - this->arrival_delay_ns);
}

int64_t ImuTiming::usualDifferenceNs() const
{
    std::vector<int64_t> sorted{
        this->differences_ns.begin(),
        this->differences_ns.end()};
    const auto lower_quartile = sorted.begin() + (sorted.size() - 1) / 4;
    std::nth_element(sorted.begin(), lower_quartile, sorted.end());
    return *lower_quartile;
}

}  // namespace lance::lidar::sick
