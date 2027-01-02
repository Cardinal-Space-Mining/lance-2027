// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Points that know which way the surface around them faces: what matching works
// on, for a scan as for a piece of the map.

#pragma once

#include <cstdint>
#include <memory>
#include <span>
#include <vector>

#include <Eigen/Geometry>


namespace lance::perception
{

using Points = std::vector<Eigen::Vector3f>;

struct Surfaces
{
    Points points;
    Points normals;  // of length 1, and either way round

    void add(const Surfaces& others);
};

/* Finds the points closest to a place. It looks at the points it was made from,
 * so these have to stay where they are. */
class PointTree
{
public:
    explicit PointTree(const Points& points);
    ~PointTree();

public:
    struct Neighbour
    {
        uint32_t index{0};
        float distance_squared_m2{0.f};
    };
    /* Fills in as many as there is room for, closest first. Returns how many
     * there were. */
    size_t findNearest(
        const Eigen::Vector3f& place,
        std::span<Neighbour> nearest) const;

protected:
    struct Index;
    std::unique_ptr<Index> index;
};

/* One point for every cell of a grid that has any: their mean. */
Points thinOut(const Points& points, float cell_m);

/* The direction in which the points around each spread the least. */
Points estimateNormals(const Points& points, const PointTree& tree);

/* How well surfaces that face these ways hold something in place, in the
 * direction that they hold it worst: 0 is not at all, as on a floor without walls
 * or along a single wall, and 1/3 the most there can be. */
double leastHold(const Points& normals);

}  // namespace lance::perception
