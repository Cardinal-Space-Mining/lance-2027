// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "lidar/bench_scan.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>


namespace lance::lidar
{

namespace
{

struct Stone
{
    float x_m;
    float y_m;
    float radius_m;
};
constexpr std::array<Stone, 4> STONES{
    {{3.1f, 1.1f, 0.18f},
     {3.4f, 3.0f, 0.20f},
     {3.8f, 4.2f, 0.15f},
     {2.9f, 2.1f, 0.12f}}
};

constexpr float WALL_HEIGHT_M = 0.6f;

/* The reflective boards, standing flat against the walls of the start corner. */
bool isOnBoard(const Eigen::Vector3f& place)
{
    constexpr float WIDTH_M = 0.7f;
    return place.z() > 0.1f && std::min(place.x(), place.y()) < 0.01f &&
           std::max(place.x(), place.y()) < WIDTH_M;
}

}  // namespace


Scan makeBenchScan(
    const RobotModel& robot,
    const Arena& arena,
    const Pose2& map_from_base,
    int64_t stamp_ns)
{
    Eigen::Isometry3d base = Eigen::Isometry3d::Identity();
    base.translate(Eigen::Vector3d{map_from_base.x_m, map_from_base.y_m, 0.});
    base.rotate(
        Eigen::AngleAxisd{map_from_base.heading_rad, Eigen::Vector3d::UnitZ()});
    const Eigen::Isometry3f sensor = (base * robot.lidar_mount()).cast<float>();
    const Eigen::Vector3f from = sensor.translation();

    Scan scan;
    scan.stamp_ns = stamp_ns;

    for (size_t beam = 0; beam < NUM_BEAMS; beam++)
    {
        const Eigen::Vector3f ray = sensor.linear() * beamDirection(beam);
        float nearest_m = std::numeric_limits<float>::infinity();
        const auto keep = [&nearest_m](float distance_m)
        {
            if (distance_m > 0.05f && distance_m < nearest_m)
            {
                nearest_m = distance_m;
            }
        };

        if (ray.z() < 0.f)  // the floor
        {
            keep(-from.z() / ray.z());
        }

        const float walls_m[] = {
            (static_cast<float>(arena.whole.min_x_m) - from.x()) / ray.x(),
            (static_cast<float>(arena.whole.max_x_m) - from.x()) / ray.x(),
            (static_cast<float>(arena.whole.min_y_m) - from.y()) / ray.y(),
            (static_cast<float>(arena.whole.max_y_m) - from.y()) / ray.y()};

        for (const float distance_m : walls_m)
        {
            if (distance_m > 0.f &&
                from.z() + distance_m * ray.z() < WALL_HEIGHT_M)
            {
                keep(distance_m);
            }
        }
        for (const Stone& stone : STONES)
        {
            const Eigen::Vector3f centre{stone.x_m, stone.y_m, 0.05f};
            const float along = ray.dot(centre - from);
            const float off_sq = (centre - from).squaredNorm() - along * along;
            const float radius_sq = stone.radius_m * stone.radius_m;
            if (off_sq < radius_sq)
            {
                keep(along - std::sqrt(radius_sq - off_sq));
            }
        }

        if (std::isfinite(nearest_m) && nearest_m < 30.f)
        {
            scan.range_mm[beam] = static_cast<uint16_t>(nearest_m * 1000.f);
            scan.intensity[beam] = 30000;
            scan.flags[beam] =
                isOnBoard(from + nearest_m * ray) ? FLAG_REFLECTOR : 0;
        }
    }

    return scan;
}

}  // namespace lance::lidar
