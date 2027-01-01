// Cardinal Space Mining Club, LANCE 2027. MIT license.

#pragma once

#include <cstdint>

#include <Eigen/Geometry>


namespace lance::lidar
{

/* One reading of the IMU in the LiDAR, in the sensor's frame. */
struct ImuSample
{
    int64_t stamp_ns{0};
    Eigen::Vector3d acceleration_mps2{0., 0., 0.};  // 9.81 up when at rest
    Eigen::Vector3d turn_rate_radps{0., 0., 0.};
    Eigen::Quaterniond orientation{1., 0., 0., 0.};  // heading from anywhere
};

}  // namespace lance::lidar
