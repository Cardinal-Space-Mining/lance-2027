// Cardinal Space Mining Club, LANCE 2027. MIT license.

// How the actuator's position, the hopper's angle and the depth of the scoops
// hang together. Hopper and bucket ladder are one piece that turns about a
// hinge at the back. In front of it an actuator pushes it up from the frame:
//
//      hinge ------- hopper pin ------- top of the ladder
//          .          /                     .
//            .       /  actuator              .
//             frame pin                        lower wheel, scoops around it

#pragma once


namespace lance
{

/* A point from the side: x ahead, z up. */
struct SidePoint
{
    double x_m{0.};
    double z_m{0.};
};

struct HopperLift
{
    SidePoint hinge;      // above the ground, in the robot's frame
    SidePoint frame_pin;  // from the hinge

    // From the hinge, when the hopper is level
    SidePoint hopper_pin;
    SidePoint lower_wheel;
    double scoop_reach_m{0.};  // from the wheel's axis to the tip of a scoop

    // The actuator between the pins, all the way in, and how far it comes out
    double shortest_m{0.};
    double stroke_m{0.};

public:
    /* Position: 0 is all the way in, which is down, and 1 all the way out.
     * Angle: 0 is level, and down is negative. */
    double angleAt(double position) const;
    double positionAt(double angle_rad) const;
    /* How much further out it has to go for a radian, where it is now. */
    double positionPerRad(double position) const;

    /* Of the lowest scoop under the tracks' plates. Negative above the ground. */
    double digDepthM(double angle_rad) const;
    double angleForDepth(double depth_m) const;

    double lowestRad() const { return this->angleAt(0.); }
    double highestRad() const { return this->angleAt(1.); }
};

}  // namespace lance
