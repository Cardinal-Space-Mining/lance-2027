// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Where the arena is: the reflective boards, seen again and again at the start of
// a match. Level comes from the odometry's frame, which the IMU made level.

#pragma once

#include <deque>
#include <optional>

#include <Eigen/Geometry>

#include "common/params.hpp"
#include "perception/alignment/boards.hpp"


namespace lance::perception
{

struct AlignmentParams
{
    double max_range_m{1.75};
    int num_agreeing{10};
    double max_spread_m{0.015};
    double max_spread_rad{0.015};
    double leaving_distance_m{1.};

    void describe(ParamSet& set);
};

class Alignment
{
public:
    explicit Alignment(const AlignmentParams& params);

public:
    /* What came back from reflectors, in the robot's frame. */
    void addScan(
        const Points& reflections,
        const Eigen::Isometry3d& odom_from_base);
    void startAgain();

    /* Nothing until enough scans agree. */
    const std::optional<Eigen::Isometry3d>& mapFromOdom() const
    {
        return this->map_from_odom;
    }

protected:
    bool isFarFromBoards(const Eigen::Isometry3d& odom_from_base) const;
    bool doAgree(const Corner& one, const Corner& other) const;
    std::optional<Corner> meanCorner() const;

protected:
    const AlignmentParams params;
    std::deque<Corner> corners;  // in the frame of the odometry, newest last
    std::optional<Eigen::Isometry3d> map_from_odom;
    std::optional<Eigen::Vector3d> aligned_at;
    bool has_left{false};
};

}  // namespace lance::perception
