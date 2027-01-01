// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Small shared geometry. Eigen for anything in 3D.

#pragma once

#include <cmath>
#include <cstdint>
#include <numbers>

#include <Eigen/Geometry>


namespace lance
{

inline constexpr double PI = std::numbers::pi;
inline constexpr double TWO_PI = 2. * std::numbers::pi;

/* A place and heading on the ground. */
struct Pose2
{
    double x_m{0.};
    double y_m{0.};
    double heading_rad{0.};
};

/* The same angle, between -pi and pi. */
inline double wrapAngle(double angle_rad)
{
    return std::remainder(angle_rad, TWO_PI);
}

/* `local`, given in the frame of `base`, in the frame that `base` is in. */
inline Pose2 compose(const Pose2& base, const Pose2& local)
{
    const double c = std::cos(base.heading_rad);
    const double s = std::sin(base.heading_rad);
    return {
        base.x_m + c * local.x_m - s * local.y_m,
        base.y_m + s * local.x_m + c * local.y_m,
        wrapAngle(base.heading_rad + local.heading_rad)};
}

inline Pose2 toPose2(const Eigen::Isometry3d& pose)
{
    const Eigen::Vector3d ahead = pose.linear().col(0);
    return {
        pose.translation().x(),
        pose.translation().y(),
        std::atan2(ahead.y(), ahead.x())};
}

}  // namespace lance
