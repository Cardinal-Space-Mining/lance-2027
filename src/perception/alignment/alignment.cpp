// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "perception/alignment/alignment.hpp"

#include <algorithm>
#include <cmath>

#include "common/geometry.hpp"


namespace lance::perception
{

using Eigen::Isometry3d;
using Eigen::Vector3d;

void AlignmentParams::describe(ParamSet& set)
{
    set.add(
        "max_range_m",
        this->max_range_m,
        0.5,
        5.,
        "Reflections further away than this aren't from the boards");
    set.add(
        "num_agreeing",
        this->num_agreeing,
        1,
        100,
        "So many scans have to agree on where the boards are");
    set.add(
        "max_spread_m",
        this->max_spread_m,
        0.001,
        0.2,
        "They agree if their corners are this close");
    set.add(
        "max_spread_rad",
        this->max_spread_rad,
        0.001,
        0.2,
        "And turned by less than this");
    set.add(
        "leaving_distance_m",
        this->leaving_distance_m,
        0.1,
        10.,
        "Having driven so far from where it found the boards, it keeps what it "
        "found");
}


static Isometry3d toIsometry(const Corner& corner)
{
    Isometry3d pose{Eigen::Translation3d{corner.place}};
    pose.rotate(Eigen::AngleAxisd{corner.heading_rad, Vector3d::UnitZ()});
    return pose;
}


Alignment::Alignment(const AlignmentParams& params) : params{params} {}

void Alignment::addScan(
    const Points& reflections,
    const Isometry3d& odom_from_base)
{
    // 5 s. People may still be moving the boards, so what was before is forgotten
    constexpr size_t MOST_CORNERS = 100;

    this->has_left = this->has_left || this->isFarFromBoards(odom_from_base);
    if (this->has_left)
    {
        return;
    }

    Points in_odom;

    for (const Eigen::Vector3f& point : reflections)
    {
        in_odom.push_back(odom_from_base.cast<float>() * point);
    }

    const auto corner = findBoards(in_odom, odom_from_base.translation().z());
    if (!corner)
    {
        return;
    }

    this->corners.push_back(*corner);
    if (this->corners.size() > MOST_CORNERS)
    {
        this->corners.pop_front();
    }

    const auto mean = this->meanCorner();
    if (!mean)
    {
        return;
    }

    this->map_from_odom = toIsometry(*mean).inverse();
    this->aligned_at = this->aligned_at.value_or(odom_from_base.translation());
}

void Alignment::startAgain()
{
    this->corners.clear();
    this->map_from_odom.reset();
    this->aligned_at.reset();
    this->has_left = false;
}

/* The odometry remembers the corner better than the boards show it later in the
 * match: at KSC their heading was then off by up to 1 degree, the odometry's by
 * 0.2. */
bool Alignment::isFarFromBoards(const Isometry3d& odom_from_base) const
{
    return this->aligned_at &&
           (odom_from_base.translation() - *this->aligned_at).norm() >
               this->params.leaving_distance_m;
}

bool Alignment::doAgree(const Corner& one, const Corner& other) const
{
    const Vector3d way = other.place - one.place;
    const double turn_rad = wrapAngle(other.heading_rad - one.heading_rad);
    return std::hypot(way.x(), way.y()) < this->params.max_spread_m &&
           std::abs(turn_rad) < this->params.max_spread_rad;
}

/* The mean of those that agree with the one that most agree with. */
std::optional<Corner> Alignment::meanCorner() const
{
    const auto numAgreeing = [this](const Corner& corner)
    {
        return std::ranges::count_if(
            this->corners,
            [&](const Corner& other) { return this->doAgree(corner, other); });
    };
    const auto middle =
        std::ranges::max_element(this->corners, {}, numAgreeing);
    const auto num_agreeing = numAgreeing(*middle);
    if (num_agreeing < this->params.num_agreeing ||
        num_agreeing * 2 <= std::ssize(this->corners))
    {
        return std::nullopt;
    }

    const auto share = 1. / static_cast<double>(num_agreeing);
    Corner mean = *middle;

    for (const Corner& corner : this->corners)
    {
        if (this->doAgree(*middle, corner))
        {
            mean.place += share * (corner.place - middle->place);
            mean.heading_rad +=
                share * wrapAngle(corner.heading_rad - middle->heading_rad);
        }
    }

    return mean;
}

}  // namespace lance::perception
