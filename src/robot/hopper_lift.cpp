// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "robot/hopper_lift.hpp"

#include <algorithm>
#include <cmath>


namespace lance
{

static double lengthOf(const SidePoint& point)
{
    return std::hypot(point.x_m, point.z_m);
}

static double directionOf(const SidePoint& point)
{
    return std::atan2(point.z_m, point.x_m);
}

// The hinge and both pins are a triangle with two sides that never change. The
// law of cosines gives the angle at the hinge from the actuator's length, and
// the length from the angle.

double HopperLift::angleAt(double position) const
{
    const double to_frame_m = lengthOf(this->frame_pin);
    const double to_hopper_m = lengthOf(this->hopper_pin);
    const double length_m = this->shortest_m + this->stroke_m * position;
    const double cosine = (to_frame_m * to_frame_m + to_hopper_m * to_hopper_m -
                           length_m * length_m) /
                          (2. * to_frame_m * to_hopper_m);
    const double at_hinge_rad = std::acos(std::clamp(cosine, -1., 1.));
    return directionOf(this->frame_pin) + at_hinge_rad -
           directionOf(this->hopper_pin);
}

double HopperLift::positionAt(double angle_rad) const
{
    const double to_frame_m = lengthOf(this->frame_pin);
    const double to_hopper_m = lengthOf(this->hopper_pin);
    const double at_hinge_rad = angle_rad + directionOf(this->hopper_pin) -
                                directionOf(this->frame_pin);
    const double length_m = std::sqrt(
        to_frame_m * to_frame_m + to_hopper_m * to_hopper_m -
        2. * to_frame_m * to_hopper_m * std::cos(at_hinge_rad));
    return (length_m - this->shortest_m) / this->stroke_m;
}

double HopperLift::positionPerRad(double position) const
{
    const double at_hinge_rad = this->angleAt(position) +
                                directionOf(this->hopper_pin) -
                                directionOf(this->frame_pin);
    const double length_m = this->shortest_m + this->stroke_m * position;
    return lengthOf(this->frame_pin) * lengthOf(this->hopper_pin) *
           std::sin(at_hinge_rad) / (length_m * this->stroke_m);
}

double HopperLift::digDepthM(double angle_rad) const
{
    const double wheel_height_m = this->hinge.z_m +
                                  this->lower_wheel.x_m * std::sin(angle_rad) +
                                  this->lower_wheel.z_m * std::cos(angle_rad);
    return this->scoop_reach_m - wheel_height_m;
}

double HopperLift::angleForDepth(double depth_m) const
{
    const double wheel_height_m = this->scoop_reach_m - depth_m;
    const double sine =
        (wheel_height_m - this->hinge.z_m) / lengthOf(this->lower_wheel);
    return std::asin(std::clamp(sine, -1., 1.)) -
           directionOf(this->lower_wheel);
}

}  // namespace lance
