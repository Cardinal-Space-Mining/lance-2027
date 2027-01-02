// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "perception/odometry/search.hpp"

#include <algorithm>
#include <functional>

#include "common/profile.hpp"


namespace lance::perception
{

using Eigen::Isometry3d;
using Eigen::Vector3d;

static std::vector<Isometry3d> posesAround(
    const Isometry3d& middle,
    double radius_m)
{
    constexpr double STEP_M = 0.3;  // matching gets half of this right

    const int num_steps = static_cast<int>(radius_m / STEP_M);
    std::vector<Isometry3d> poses;

    for (int x = -num_steps; x <= num_steps; x++)
    {
        for (int y = -num_steps; y <= num_steps; y++)
        {
            const Vector3d offset{x * STEP_M, y * STEP_M, 0.};
            if (offset.norm() <= radius_m)
            {
                poses.push_back(Eigen::Translation3d{offset} * middle);
            }
        }
    }

    return poses;
}

/* Every n-th point, for a first look. */
static Surfaces sampleOf(const Surfaces& scan)
{
    constexpr size_t NUM_POINTS = 300;
    const size_t step = std::max<size_t>(1, scan.points.size() / NUM_POINTS);
    Surfaces sample;

    for (size_t i = 0; i < scan.points.size(); i += step)
    {
        sample.points.push_back(scan.points[i]);
        sample.normals.push_back(scan.normals[i]);
    }

    return sample;
}

Registration searchPose(
    const Surfaces& scan,
    const Surfaces& map,
    const PointTree& map_tree,
    const Isometry3d& guess,
    double radius_m,
    const MatchLimits& limits)
{
    PROFILE_SCOPE("perception/search");

    constexpr MatchLimits ROUGHLY{
        .max_distance_m = 0.5,
        .robust_distance_m = 0.1};
    constexpr size_t NUM_CLOSER_LOOKS = 15;

    struct Candidate
    {
        Isometry3d pose;
        double fit;
    };
    const Surfaces sample = sampleOf(scan);
    std::vector<Candidate> candidates;

    for (const Isometry3d& pose : posesAround(guess, radius_m))
    {
        candidates.push_back(
            {pose, fitAt(sample, map, map_tree, pose, ROUGHLY)});
    }

    std::ranges::sort(candidates, std::greater{}, &Candidate::fit);
    candidates.resize(std::min(candidates.size(), NUM_CLOSER_LOOKS));
    Registration best;

    for (const Candidate& candidate : candidates)
    {
        const Registration found =
            registerScan(scan, map, map_tree, candidate.pose, limits);
        if (found.fit > best.fit)
        {
            best = found;
        }
    }

    return best;
}

}  // namespace lance::perception
