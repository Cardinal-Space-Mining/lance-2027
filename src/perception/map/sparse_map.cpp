// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "perception/map/sparse_map.hpp"

#include <algorithm>
#include <cmath>


namespace lance::perception
{

using Eigen::Vector3f;

namespace
{

// The sensor doesn't see surfaces flatter than this (sine). What looks like one
// is a streak of points along the beams: an edge, or somebody who walked through
constexpr float LEAST_INCIDENCE = 0.05f;
// How much further than it passes beside a point a beam has to go on behind it
constexpr float LEAST_BEYOND_RATIO = 3.f;
// Up to so many times its radius away a beam just misses a point
constexpr float NEAR_MISS_RATIO = 2.f;
// Points with so many others around them are on something
constexpr int SAFE_NEIGHBOURS = 8;


bool isHardlySeen(const Voxel& voxel)
{
    constexpr int MOST_HITS = 5;
    return voxel.num_hits <= MOST_HITS &&
           voxel.num_neighbours < SAFE_NEIGHBOURS;
}

bool isAlone(const Voxel& voxel)
{
    constexpr int MOST_HITS = 2;
    constexpr int MOST_NEIGHBOURS = 3;
    return voxel.num_hits <= MOST_HITS &&
           voxel.num_neighbours <= MOST_NEIGHBOURS;
}

/* How far before or behind a point a beam can end with both on the same rough
 * surface, for every m that it passes beside the point. */
float grazingRatio(const Beam& beam, const Surface& surface)
{
    if (!std::isfinite(surface.curvature))
    {
        return LEAST_BEYOND_RATIO;
    }

    // The rougher the surface, the less certain its normal
    const float incidence = std::abs(beam.direction.dot(surface.normal)) -
                            std::sqrt(surface.curvature);
    return 1.f / std::max(incidence, LEAST_INCIDENCE);
}

std::vector<Beam> beamsTo(const Points& points, const Vector3f& lidar)
{
    std::vector<Beam> beams;
    beams.reserve(points.size());

    for (const Vector3f& point : points)
    {
        const Vector3f way = point - lidar;
        const float length_m = way.norm();
        if (length_m > 0.f)
        {
            beams.push_back({way / length_m, length_m});
        }
    }

    return beams;
}

}  // namespace


void SparseMapParams::describe(ParamSet& set)
{
    set.add(
        "cell_m",
        this->cell_m,
        0.01,
        0.1,
        "The map has at most one point for every cell of this size");
    set.add(
        "range_m",
        this->range_m,
        1.,
        15.,
        "Returns further away than this aren't mapped");
    set.add(
        "beam_radius_rad",
        this->beam_radius_rad,
        0.002,
        0.05,
        "So far beside a beam it still touches a point");
    set.add(
        "beam_radius_m",
        this->beam_radius_m,
        0.002,
        0.05,
        "But never further than this");
    set.add(
        "surface_thickness_m",
        this->surface_thickness_m,
        0.,
        0.1,
        "A beam that ends within half of this from a surface is on it");
    set.add(
        "replaced_depth_m",
        this->replaced_depth_m,
        0.,
        0.5,
        "A new surface removes what is up to this far behind it");
    set.add(
        "kept_range_m",
        this->kept_range_m,
        2.,
        50.,
        "What is further ahead, behind or beside the robot is forgotten");
    set.add(
        "kept_height_m",
        this->kept_height_m,
        0.3,
        20.,
        "The same above and below it");
}


SparseMap::SparseMap(const RobotModel& robot, const SparseMapParams& params) :
    lidar_at_base{robot.lidar_mount().translation()},
    kept_reach_m{
        static_cast<float>(params.kept_range_m),
        static_cast<float>(params.kept_range_m),
        static_cast<float>(params.kept_height_m)},
    cell_m{static_cast<float>(params.cell_m)},
    range_m{static_cast<float>(params.range_m)},
    beam_radius_rad{static_cast<float>(params.beam_radius_rad)},
    beam_radius_m{static_cast<float>(params.beam_radius_m)},
    surface_thickness_m{static_cast<float>(params.surface_thickness_m)},
    replaced_depth_m{static_cast<float>(params.replaced_depth_m)},
    voxels{this->cell_m},
    beams{this->beam_radius_rad}
{
}

void SparseMap::addScan(
    const Eigen::Isometry3d& map_from_base,
    const Points& points)
{
    const Eigen::Isometry3f pose = map_from_base.cast<float>();
    const Vector3f lidar = (map_from_base * this->lidar_at_base).cast<float>();
    const VoxelGrid::Box kept{
        pose.translation() - this->kept_reach_m,
        pose.translation() + this->kept_reach_m};

    Points seen;
    seen.reserve(points.size());
    for (const Vector3f& point : points)
    {
        seen.push_back(pose * point);
    }

    this->forgetOutside(kept);
    this->beams.rebuild(beamsTo(seen, lidar));
    this->removeWhatIsGone(lidar);

    for (const Vector3f& point : seen)
    {
        if ((point - lidar).norm() <= this->range_m && kept.contains(point))
        {
            this->voxels.add(point);
        }
    }

    this->num_scans++;
}

void SparseMap::forgetOutside(const VoxelGrid::Box& kept)
{
    this->removeIf(
        this->voxels.blocksAcross(kept),
        [&](const Voxel& voxel) { return !kept.contains(voxel.point); });
}

void SparseMap::removeWhatIsGone(const Vector3f& lidar)
{
    const Vector3f reach = Vector3f::Constant(this->range_m);

    this->removeIf(
        this->voxels.blocksIn({lidar - reach, lidar + reach}),
        [&](Voxel& voxel)
        {
            const Vector3f place = voxel.point - lidar;
            const float range_m = place.norm();
            return range_m > 0.f && range_m <= this->range_m &&
                   this->isGone(voxel, {place, place / range_m, range_m});
        });
}

/* What one point loses, its neighbours are only told when all were asked. */
template<typename IsGone>
void SparseMap::removeIf(const VoxelGrid::Blocks& blocks, IsGone&& is_gone)
{
    this->gone.clear();

    for (VoxelGrid::Block* block : blocks)
    {
        for (size_t index = 0; index < block->voxels.size(); index++)
        {
            if (is_gone(block->voxels[index]))
            {
                this->gone.push_back({block, index});
            }
        }
    }

    this->voxels.remove(this->gone);
}


// --- Evidence ----------------------------------------------------------------

// The next two run for every beam near every point of the map, 100,000 points in
// every scan. Left to itself GCC calls them one by one, which takes a tenth longer
#define IN_THE_LOOP [[gnu::always_inline]] inline

IN_THE_LOOP bool SparseMap::isGone(Voxel& voxel, const Target& target) const
{
    constexpr int MOST_DOUBTS = 10;
    constexpr int MOST_MISSES = 12;

    Evidence evidence;

    for (const Beam& beam : this->beams.near(target.direction))
    {
        this->weigh(beam, target, voxel, evidence);

        if (evidence.is_hit)
        {
            voxel.num_misses = 0;
            voxel.num_doubts = 0;
            return false;
        }
    }

    if (evidence.is_passed_through || evidence.is_replaced)
    {
        return true;
    }

    const bool is_its_turn = this->isItsTurn(voxel);
    const bool hangs_in_the_air =
        is_its_turn && !evidence.is_hidden && this->isPassedBelow(target);

    voxel.num_doubts += evidence.is_just_missed || hangs_in_the_air;
    voxel.num_misses += (evidence.is_hidden && isHardlySeen(voxel)) ||
                        (is_its_turn && isAlone(voxel));
    return voxel.num_doubts >= std::min<int>(voxel.num_hits, MOST_DOUBTS) ||
           voxel.num_misses >= MOST_MISSES;
}

/* What takes longer is done for a third of the points in every scan. */
bool SparseMap::isItsTurn(const Voxel& voxel) const
{
    constexpr uint32_t NUM_TURNS = 3;
    return (static_cast<uint32_t>(voxel.cell.sum()) + this->num_scans) %
               NUM_TURNS ==
           0;
}

IN_THE_LOOP void SparseMap::weigh(
    const Beam& beam,
    const Target& target,
    Voxel& voxel,
    Evidence& evidence) const
{
    const float near_miss_m = NEAR_MISS_RATIO * this->beam_radius_m;
    const float along_m = target.place.dot(beam.direction);
    const float aside_squared_m2 =
        (target.place - along_m * beam.direction).squaredNorm();
    if (aside_squared_m2 > near_miss_m * near_miss_m)
    {
        return;
    }

    const float aside_m = std::sqrt(aside_squared_m2);
    const float beyond_m = beam.length_m - along_m;

    if (aside_m > this->beam_radius_m ||
        aside_m > this->beam_radius_rad * target.range_m)
    {
        evidence.is_just_missed |=
            this->isJustMissed(beam, target, along_m, aside_m, voxel);
        return;
    }

    if (std::abs(beyond_m) <= this->cell_m)
    {
        evidence.is_hit = true;
        return;
    }

    const Surface& surface = this->voxels.surfaceAt(voxel);

    if (!surface.isFlat())
    {
        const float unsure_m =
            this->cell_m + grazingRatio(beam, surface) * aside_m;
        if (std::abs(beyond_m) > unsure_m)
        {
            this->weighEnd(beyond_m, 1.f, evidence);
        }

        return;
    }

    const float slope = beam.direction.dot(surface.normal);
    if (std::abs(slope) < LEAST_INCIDENCE)
    {
        evidence.is_passed_through |= beyond_m > 2.f * this->cell_m;
        return;
    }

    // A beam that meets the surface elsewhere went past the point
    const float crossing_m = target.place.dot(surface.normal) / slope;
    if (std::abs(crossing_m - along_m) <= 2.f * this->cell_m)
    {
        this->weighEnd(beam.length_m - crossing_m, std::abs(slope), evidence);
    }
}

#undef IN_THE_LOOP

/* A beam that ends so far behind a surface, or before it if that is negative. */
void SparseMap::weighEnd(float beyond_m, float incidence, Evidence& evidence)
    const
{
    const float depth_m = std::abs(beyond_m) * incidence;

    if (std::abs(beyond_m) <= this->cell_m ||
        depth_m <= this->surface_thickness_m * 0.5f)
    {
        evidence.is_hit = true;
    }
    else if (beyond_m > 0.f)
    {
        evidence.is_passed_through = true;
    }
    else if (depth_m < this->replaced_depth_m)
    {
        evidence.is_replaced = true;
    }
    else
    {
        evidence.is_hidden = true;
    }
}

/* Whether a beam close beside a point with little around it goes on behind, and
 * not just to the surface that the point is on. */
bool SparseMap::isJustMissed(
    const Beam& beam,
    const Target& target,
    float along_m,
    float aside_m,
    Voxel& voxel) const
{
    if (voxel.num_neighbours >= SAFE_NEIGHBOURS ||
        beam.length_m - along_m <= this->cell_m + LEAST_BEYOND_RATIO * aside_m)
    {
        return false;
    }

    const Surface& surface = this->voxels.surfaceAt(voxel);
    const Vector3f beyond = beam.direction * beam.length_m - target.place;
    return !surface.isFlat() ||
           std::abs(beyond.dot(surface.normal)) > 1.5f * this->cell_m;
}

/* Ground that falls away behind an edge is close below the point, and a beam
 * that only just clears the edge doesn't go far beyond it. */
bool SparseMap::isPassedBelow(const Target& target) const
{
    constexpr float RING_SPACING_RAD = 0.09f;  // the multiScan's 5 degrees

    const Beam* beam =
        this->beams.nextBelow(target.direction, RING_SPACING_RAD);
    if (!beam)
    {
        return false;
    }

    const float along_m = target.place.dot(beam->direction);
    const float aside_m = (target.place - along_m * beam->direction).norm();
    return beam->length_m - along_m >
           this->cell_m + LEAST_BEYOND_RATIO * aside_m;
}

}  // namespace lance::perception
