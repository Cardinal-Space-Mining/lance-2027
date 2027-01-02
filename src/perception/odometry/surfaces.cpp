// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "perception/odometry/surfaces.hpp"

#include <algorithm>
#include <array>

#include <Eigen/Eigenvalues>
#include <nanoflann.hpp>


namespace lance::perception
{

// --- Nearest points ----------------------------------------------------------

/* What nanoflann wants to know about our points. */
struct PointSource
{
    const Points& points;

    size_t kdtree_get_point_count() const { return this->points.size(); }
    float kdtree_get_pt(size_t index, size_t axis) const
    {
        return this->points[index][static_cast<Eigen::Index>(axis)];
    }
    template<typename Box>
    bool kdtree_get_bbox(Box&) const
    {
        return false;
    }
};

struct PointTree::Index
{
    using Distance = nanoflann::L2_Simple_Adaptor<float, PointSource>;
    using Tree =
        nanoflann::KDTreeSingleIndexAdaptor<Distance, PointSource, 3, uint32_t>;

    PointSource source;
    Tree tree;

    explicit Index(const Points& points) : source{points}, tree{3, source} {}
};


PointTree::PointTree(const Points& points) :
    index{std::make_unique<Index>(points)}
{
}

PointTree::~PointTree() = default;

size_t PointTree::findNearest(
    const Eigen::Vector3f& place,
    std::span<Neighbour> nearest) const
{
    constexpr size_t MOST = 32;
    std::array<uint32_t, MOST> indices;
    std::array<float, MOST> distances;

    const size_t num_found = this->index->tree.knnSearch(
        place.data(),
        std::min(nearest.size(), MOST),
        indices.data(),
        distances.data());

    for (size_t i = 0; i < num_found; i++)
    {
        nearest[i] = {indices[i], distances[i]};
    }

    return num_found;
}


// --- Surfaces ----------------------------------------------------------------

void Surfaces::add(const Surfaces& others)
{
    this->points.insert(
        this->points.end(),
        others.points.begin(),
        others.points.end());
    this->normals.insert(
        this->normals.end(),
        others.normals.begin(),
        others.normals.end());
}

Points thinOut(const Points& points, float cell_m)
{
    struct Entry
    {
        uint64_t cell;
        uint32_t point;
    };
    std::vector<Entry> entries;
    entries.reserve(points.size());

    for (size_t i = 0; i < points.size(); i++)
    {
        // 21 bits an axis: 62 km each way, with cells of 6 cm
        const Eigen::Vector3i place =
            (points[i] / cell_m).array().floor().cast<int>() + (1 << 20);
        entries.push_back(
            {static_cast<uint64_t>(place.z()) << 42 |
                 static_cast<uint64_t>(place.y()) << 21 |
                 static_cast<uint64_t>(place.x()),
             static_cast<uint32_t>(i)});
    }

    std::ranges::sort(entries, {}, &Entry::cell);

    Points thinned;

    for (size_t begin = 0; begin < entries.size();)
    {
        Eigen::Vector3f sum = Eigen::Vector3f::Zero();
        size_t end = begin;

        for (; end < entries.size() && entries[end].cell == entries[begin].cell;
             end++)
        {
            sum += points[entries[end].point];
        }

        thinned.push_back(sum / static_cast<float>(end - begin));
        begin = end;
    }

    return thinned;
}

Points estimateNormals(const Points& points, const PointTree& tree)
{
    constexpr size_t NUM_NEIGHBOURS = 15;
    std::array<PointTree::Neighbour, NUM_NEIGHBOURS> around;
    Points normals;
    normals.reserve(points.size());

    for (const Eigen::Vector3f& point : points)
    {
        const size_t num_found = tree.findNearest(point, around);

        // From the point, or the digits of a float aren't enough
        Eigen::Vector3d sum = Eigen::Vector3d::Zero();
        Eigen::Matrix3d squares = Eigen::Matrix3d::Zero();

        for (size_t i = 0; i < num_found; i++)
        {
            const Eigen::Vector3d offset =
                (points[around[i].index] - point).cast<double>();
            sum += offset;
            squares += offset * offset.transpose();
        }

        const Eigen::Matrix3d spread =
            squares - sum * sum.transpose() / static_cast<double>(num_found);
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver;
        solver.computeDirect(spread);
        normals.push_back(solver.eigenvectors().col(0).cast<float>());
    }

    return normals;
}

double leastHold(const Points& normals)
{
    Eigen::Matrix3d sum = Eigen::Matrix3d::Zero();

    for (const Eigen::Vector3f& normal : normals)
    {
        sum += (normal * normal.transpose()).cast<double>();
    }

    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver{
        sum,
        Eigen::EigenvaluesOnly};
    return solver.eigenvalues()[0] / static_cast<double>(normals.size());
}

}  // namespace lance::perception
