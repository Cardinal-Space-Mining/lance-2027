// Cardinal Space Mining Club, LANCE 2027. MIT license.

// How much is in the hopper, from how the motors turned: what the scoops passed
// through, less what the belt carried out. Nothing weighs it.
//
// At KSC 2026 it is within 6 kg (RMS, 39 lifts) of the weight that the lift's
// motor felt, which is itself good to a fifth. Its three weights per litre were
// chosen on those recordings. What it doesn't know:
//
// - What was there when the program started, and what sticks in the hopper: after
//   two of KSC's eight dumps 15 to 18 kg stayed, and this says 1 to 3.
// - Tracks that spin. They count as driving, as control does without perception.
// - How loose the ground is. In LunaSIM's fresh bed it said 16 kg for 24.

#pragma once

#include <optional>

#include "common/params.hpp"
#include "robot/robot_state.hpp"


namespace lance::control
{

struct HopperParams
{
    double kept_kg_per_l{0.6};
    double scoop_kg_per_l{1.5};
    double full_kg_per_l{1.2};

    void describe(ParamSet& set);
};

class HopperLoad
{
public:
    HopperLoad(const RobotModel& robot, const HopperParams& params) :
        robot{robot},
        params{params}
    {
    }

public:
    void update(const MotorStates& states);

    double loadKg() const { return this->load_kg; }

protected:
    /* How far everything has moved since the program started. */
    struct Travel
    {
        int64_t stamp_ns{0};
        double tracks_m{0.};
        double scoops_m{0.};
        double belt_m{0.};
        double depth_m{0.};  // of the scoops, 0 above the ground
    };

    Travel travelOf(const MotorStates& states) const;
    /* False when a motor's controller restarted and counts from elsewhere. */
    bool isPossible(const Travel& from, const Travel& to) const;

    double passedThroughL(const Travel& from, const Travel& to);
    double holeL(double depth_m) const;
    void fill(double kg);
    void unload(double belt_m);

protected:
    const RobotModel& robot;
    const HopperParams& params;

    std::optional<Travel> last;
    double load_kg{0.};
    /* How far the soil has moved on from where the scoops drop it. */
    double moved_on_m{0.};

    /* The hole that the scoops are in. Up and down in it digs nothing new. */
    double hole_depth_m{0.};
    double hole_at_m{0.};
};

}  // namespace lance::control
