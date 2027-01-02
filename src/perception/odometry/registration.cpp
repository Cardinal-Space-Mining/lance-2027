// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "perception/odometry/registration.hpp"

#include <algorithm>
#include <optional>


namespace lance::perception
{

namespace
{

using Eigen::Isometry3d;
using Eigen::Matrix3d;
using Eigen::Vector3d;
using Matrix6d = Eigen::Matrix<double, 6, 6>;
using Vector6d = Eigen::Matrix<double, 6, 1>;

/* How sure a point is across its surface, against 1 along it (m^2). */
constexpr double VARIANCE_ACROSS = 1e-3;

struct Match
{
    Vector3d scan_point;
    Vector3d map_point;
    Matrix3d weight;  // the inverse of both points' covariance
    double trust;
};

/* The sum of all matches' costs around a pose, as a quadratic function of a
 * small turn and a small step of the scan. */
struct Costs
{
    Matrix6d curvature{Matrix6d::Zero()};
    Vector6d slope{Vector6d::Zero()};
    double sum{0.};
};


Matrix3d crossMatrix(const Vector3d& v)
{
    Matrix3d matrix;
    matrix << 0., -v.z(), v.y(), v.z(), 0., -v.x(), -v.y(), v.x(), 0.;
    return matrix;
}

/* A surface's covariance is 1 along it and VARIANCE_ACROSS across, whichever way
 * it faces. Adding both and inverting gives what a distance costs. */
Matrix3d weightOf(const Vector3d& normal_a, const Vector3d& normal_b)
{
    const Matrix3d covariance =
        2. * Matrix3d::Identity() -
        (1. - VARIANCE_ACROSS) *
            (normal_a * normal_a.transpose() + normal_b * normal_b.transpose());
    return covariance.inverse();
}

/* Geman-McClure: squared, since the weight is the derivative of its cost. */
double trustIn(double cost, double robust_distance_m)
{
    if (robust_distance_m <= 0.)
    {
        return 1.;
    }

    const double scale =
        robust_distance_m * robust_distance_m / (2. * VARIANCE_ACROSS);
    const double share = scale / (scale + cost);
    return share * share;
}

std::vector<Match> findMatches(
    const Surfaces& scan,
    const Surfaces& map,
    const PointTree& map_tree,
    const Isometry3d& map_from_scan,
    const MatchLimits& limits)
{
    const auto max_distance_squared =
        static_cast<float>(limits.max_distance_m * limits.max_distance_m);
    const Eigen::Isometry3f pose = map_from_scan.cast<float>();
    std::vector<Match> matches;
    matches.reserve(scan.points.size());

    for (size_t i = 0; i < scan.points.size(); i++)
    {
        const Eigen::Vector3f place = pose * scan.points[i];
        PointTree::Neighbour nearest;

        if (!map_tree.findNearest(place, {&nearest, 1}) ||
            nearest.distance_squared_m2 > max_distance_squared)
        {
            continue;
        }

        const Eigen::Vector3f& map_point = map.points[nearest.index];
        const Vector3d off_by = (map_point - place).cast<double>();
        const Matrix3d weight = weightOf(
            map.normals[nearest.index].cast<double>(),
            (pose.linear() * scan.normals[i]).cast<double>());
        const double trust =
            trustIn(off_by.dot(weight * off_by), limits.robust_distance_m);

        matches.push_back(
            {scan.points[i].cast<double>(),
             map_point.cast<double>(),
             trust * weight,
             trust});
    }

    return matches;
}

Costs addUp(const std::vector<Match>& matches, const Isometry3d& map_from_scan)
{
    Costs costs;

    for (const Match& match : matches)
    {
        const Vector3d place = map_from_scan * match.scan_point;
        const Vector3d pull = match.weight * (match.map_point - place);
        const Matrix3d lever = crossMatrix(place);
        const Matrix3d weighted_lever = match.weight * lever;

        costs.curvature.topLeftCorner<3, 3>() +=
            lever.transpose() * weighted_lever;
        costs.curvature.bottomLeftCorner<3, 3>() -= weighted_lever;
        costs.curvature.bottomRightCorner<3, 3>() += match.weight;
        costs.slope.head<3>() += lever.transpose() * pull;
        costs.slope.tail<3>() -= pull;
        costs.sum += (match.map_point - place).dot(pull);
    }

    costs.curvature.topRightCorner<3, 3>() =
        costs.curvature.bottomLeftCorner<3, 3>().transpose();
    return costs;
}

double sumAt(const std::vector<Match>& matches, const Isometry3d& map_from_scan)
{
    double sum = 0.;

    for (const Match& match : matches)
    {
        const Vector3d off_by =
            match.map_point - map_from_scan * match.scan_point;
        sum += off_by.dot(match.weight * off_by);
    }

    return sum;
}

double shareOnMap(const std::vector<Match>& matches, const Surfaces& scan)
{
    double sum = 0.;

    for (const Match& match : matches)
    {
        sum += match.trust;
    }

    return sum / static_cast<double>(scan.points.size());
}

Isometry3d toMotion(const Vector6d& turn_and_step)
{
    const Vector3d turn = turn_and_step.head<3>();
    const double angle = turn.norm();
    Isometry3d motion = Isometry3d::Identity();
    motion.translation() = turn_and_step.tail<3>();

    if (angle > 0.)
    {
        motion.linear() =
            Eigen::AngleAxisd{angle, turn / angle}.toRotationMatrix();
    }

    return motion;
}

bool isSmall(const Isometry3d& motion)
{
    constexpr double SMALL_STEP_M = 5e-4;
    constexpr double SMALL_TURN_RAD = 2e-3;
    return motion.translation().cwiseAbs().maxCoeff() < SMALL_STEP_M &&
           (motion.linear() - Matrix3d::Identity()).cwiseAbs().maxCoeff() <
               SMALL_TURN_RAD;
}

/* Levenberg-Marquardt: the more a step disappoints, the shorter and steeper the
 * next one. */
class Descent
{
public:
    /* The motion that lowers the cost of these matches. Nothing if none does. */
    std::optional<Isometry3d> step(
        const std::vector<Match>& matches,
        const Isometry3d& pose)
    {
        const Costs costs = addUp(matches, pose);

        if (this->damping < 0.)
        {
            this->damping =
                1e-9 * costs.curvature.diagonal().cwiseAbs().maxCoeff();
        }

        double raise = 2.;

        for (int attempt = 0; attempt < 10; attempt++)
        {
            const Vector6d step =
                (costs.curvature + this->damping * Matrix6d::Identity())
                    .ldlt()
                    .solve(-costs.slope);
            const Isometry3d motion = toMotion(step);
            const double gain = costs.sum - sumAt(matches, motion * pose);
            const double promised =
                step.dot(this->damping * step - costs.slope);

            if (gain / promised >= 0.)
            {
                const double kept = 2. * gain / promised - 1.;
                this->damping *= std::max(1. / 3., 1. - kept * kept * kept);
                return motion;
            }

            if (isSmall(motion))
            {
                return Isometry3d::Identity();
            }

            this->damping *= raise;
            raise *= 2.;
        }

        return std::nullopt;
    }

protected:
    double damping{-1.};
};

}  // namespace


Registration registerScan(
    const Surfaces& scan,
    const Surfaces& map,
    const PointTree& map_tree,
    const Isometry3d& guess,
    const MatchLimits& limits)
{
    constexpr int MOST_STEPS = 48;
    Registration result{.map_from_scan = guess};
    Descent descent;
    bool has_settled = false;

    for (int i = 0; i < MOST_STEPS && !has_settled; i++)
    {
        const std::vector<Match> matches =
            findMatches(scan, map, map_tree, result.map_from_scan, limits);
        const auto motion = descent.step(matches, result.map_from_scan);
        if (!motion)
        {
            break;
        }

        result.fit = shareOnMap(matches, scan);
        result.map_from_scan = *motion * result.map_from_scan;
        has_settled = isSmall(*motion);
    }

    return result;
}

double fitAt(
    const Surfaces& scan,
    const Surfaces& map,
    const PointTree& map_tree,
    const Isometry3d& map_from_scan,
    const MatchLimits& limits)
{
    return shareOnMap(
        findMatches(scan, map, map_tree, map_from_scan, limits),
        scan);
}

}  // namespace lance::perception
