// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "perception/alignment/boards.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <random>

#include <Eigen/Eigenvalues>
#include <Eigen/LU>

#include "common/geometry.hpp"


namespace lance::perception
{

using Eigen::Vector3d;
using Eigen::Vector3f;

namespace
{

struct Plane
{
    Vector3f normal;
    Vector3f middle;

    bool contains(const Vector3f& point) const
    {
        constexpr float THICKNESS_M = 0.01f;
        return std::abs(this->normal.dot(point - this->middle)) < THICKNESS_M;
    }
    double headingRad() const
    {
        return std::atan2(this->normal.y(), this->normal.x());
    }
};

/* One along the wall x = 0, the other along y = 0. Their normals point into the
 * arena. */
struct Boards
{
    Plane west;
    Plane south;
};

using Condition = std::function<bool(const Vector3f& normal)>;

constexpr size_t LEAST_POINTS_ON_BOARD = 80;

}  // namespace


/* The plane with the most points on it, among many through three of them. */
static Plane likeliestPlane(const Points& points, const Condition& can_be)
{
    // If 4 in 10 points are on a board, all tries miss it once in 700 times
    constexpr int NUM_TRIES = 100;

    std::minstd_rand random;
    Plane likeliest{Vector3f::Zero(), Vector3f::Zero()};
    std::ptrdiff_t most = 0;

    for (int i = 0; i < NUM_TRIES; i++)
    {
        const Vector3f& a = points[random() % points.size()];
        const Vector3f& b = points[random() % points.size()];
        const Vector3f& c = points[random() % points.size()];
        const Plane plane{(b - a).cross(c - a).normalized(), a};
        if (plane.normal.isZero() || !can_be(plane.normal))
        {
            continue;
        }

        const auto num_on_it = std::ranges::count_if(
            points,
            [&](const Vector3f& point) { return plane.contains(point); });

        if (num_on_it > most)
        {
            most = num_on_it;
            likeliest = plane;
        }
    }

    return likeliest;
}

static Plane fitPlane(const Points& points)
{
    Vector3f middle = Vector3f::Zero();
    for (const Vector3f& point : points)
    {
        middle += point / static_cast<float>(points.size());
    }

    Eigen::Matrix3d spread = Eigen::Matrix3d::Zero();

    for (const Vector3f& point : points)
    {
        const Vector3d offset = (point - middle).cast<double>();
        spread += offset * offset.transpose();
    }

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver;
    solver.computeDirect(spread);
    return {solver.eigenvectors().col(0).cast<float>(), middle};
}

/* Takes the points that lie on the plane out of the others. */
static Points takePoints(Points& points, const Plane& plane)
{
    const auto on_it = std::ranges::stable_partition(
        points,
        [&](const Vector3f& point) { return !plane.contains(point); });
    Points taken{on_it.begin(), on_it.end()};
    points.erase(on_it.begin(), on_it.end());
    return taken;
}

/* Takes the board's points out of the others. */
static std::optional<Plane> takeBoard(Points& points, const Condition& can_be)
{
    if (points.size() < LEAST_POINTS_ON_BOARD)
    {
        return std::nullopt;
    }

    const Plane roughly = likeliestPlane(points, can_be);
    const Points on_it = takePoints(points, roughly);
    if (on_it.size() < LEAST_POINTS_ON_BOARD)
    {
        return std::nullopt;
    }

    return fitPlane(on_it);
}

static Boards sortBoards(Plane one, Plane other)
{
    // In a corner each of them lies in front of the other
    const Vector3f way = other.middle - one.middle;
    one.normal *= one.normal.dot(way) < 0.f ? -1.f : 1.f;
    other.normal *= other.normal.dot(way) > 0.f ? -1.f : 1.f;

    const bool is_in_order = one.normal.cross(other.normal).z() > 0.f;
    return is_in_order ? Boards{one, other} : Boards{other, one};
}

static std::optional<Boards> segmentBoards(Points points)
{
    // Far more than people misplace them: what is beyond is something else
    constexpr double MAX_LEAN_RAD = 0.26;
    constexpr double MAX_SKEW_RAD = 0.2;

    const auto first = takeBoard(
        points,
        [](const Vector3f& normal)
        { return std::abs(normal.z()) < std::sin(MAX_LEAN_RAD); });

    if (!first)
    {
        return std::nullopt;
    }

    const Vector3f across = Vector3f::UnitZ().cross(first->normal).normalized();
    const auto second = takeBoard(
        points,
        [&](const Vector3f& normal)
        { return std::abs(normal.dot(across)) > std::cos(MAX_SKEW_RAD); });

    if (!second)
    {
        return std::nullopt;
    }

    const Boards boards = sortBoards(*first, *second);
    const Vector3f seam =
        boards.west.normal.cross(boards.south.normal).normalized();
    return seam.z() > std::cos(MAX_LEAN_RAD) ? std::optional{boards}
                                             : std::nullopt;
}

static Corner cornerOf(const Boards& boards, double ground_m)
{
    // On the ground they meet where the map begins, however they lean
    Eigen::Matrix3d normals;
    normals.row(0) = boards.west.normal.cast<double>();
    normals.row(1) = boards.south.normal.cast<double>();
    normals.row(2) = Vector3d::UnitZ();
    const Vector3d offsets{
        boards.west.normal.dot(boards.west.middle),
        boards.south.normal.dot(boards.south.middle),
        ground_m};

    const double x_rad = boards.west.headingRad();
    const double opening_rad = wrapAngle(boards.south.headingRad() - x_rad);
    return {
        normals.partialPivLu().solve(offsets),
        x_rad + (opening_rad - PI / 2.) / 2.};
}

std::optional<Corner> findBoards(const Points& reflections, double ground_m)
{
    constexpr size_t LEAST_POINTS = 300;
    constexpr float CELL_M = 0.03f;

    const Points points = thinOut(reflections, CELL_M);
    if (points.size() < LEAST_POINTS)
    {
        return std::nullopt;
    }

    const auto boards = segmentBoards(points);
    return boards ? std::optional{cornerOf(*boards, ground_m)} : std::nullopt;
}

}  // namespace lance::perception
