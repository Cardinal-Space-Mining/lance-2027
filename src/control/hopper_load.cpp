// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "control/hopper_load.hpp"

#include <algorithm>
#include <cmath>


namespace lance::control
{

static constexpr double LITRES_PER_M3 = 1000.;


void HopperParams::describe(ParamSet& set)
{
    set.add(
        "kept_kg_per_l",
        this->kept_kg_per_l,
        0.,
        2.,
        "What gets into the hopper of a litre that the scoops pass through. The "
        "rest falls off or was dug before");
    set.add(
        "scoop_kg_per_l",
        this->scoop_kg_per_l,
        0.,
        2.,
        "Weight of a litre in the scoops, which can't bring up more");
    set.add(
        "full_kg_per_l",
        this->full_kg_per_l,
        0.,
        2.,
        "Weight of a litre in the full hopper, which then spills");
}

void HopperLoad::update(const MotorStates& states)
{
    const Travel now = this->travelOf(states);

    if (this->last && this->isPossible(*this->last, now))
    {
        const double scoops =
            std::max(now.scoops_m - this->last->scoops_m, 0.) *
            this->robot.num_scoops / this->robot.scoop_chain_length_m;
        const double most_kg =
            scoops * this->robot.scoop_load_l * this->params.scoop_kg_per_l;
        const double dug_kg =
            this->passedThroughL(*this->last, now) * this->params.kept_kg_per_l;

        this->unload(now.belt_m - this->last->belt_m);
        this->fill(std::min(dug_kg, most_kg));
    }
    else
    {
        this->hole_at_m = now.tracks_m;
    }

    this->last = now;
}

HopperLoad::Travel HopperLoad::travelOf(const MotorStates& states) const
{
    const auto& motors = states.motors;
    const double angle_rad = hopperAngle(this->robot, states);
    return {
        .stamp_ns = states.stamp_ns,
        .tracks_m = (motors[TRACK_LEFT].position_turns +
                     motors[TRACK_RIGHT].position_turns) /
                    2. * this->robot.tracks.metresPerMotorTurn(),
        .scoops_m = motors[TRENCHER].position_turns *
                    this->robot.trencher.metresPerMotorTurn(),
        .belt_m = motors[HOPPER_BELT].position_turns *
                  this->robot.hopper_belt.metresPerMotorTurn(),
        .depth_m = std::max(this->robot.hopper_lift.digDepthM(angle_rad), 0.)};
}

bool HopperLoad::isPossible(const Travel& from, const Travel& to) const
{
    static constexpr double MARGIN = 1.5;
    static constexpr double SLACK_M = 0.02;  // readings don't come evenly
    const double most_s =
        std::max(static_cast<double>(to.stamp_ns - from.stamp_ns) * 1e-9, 0.) *
        MARGIN;
    const auto is_within = [most_s](double way_m, double speed_mps)
    { return std::abs(way_m) <= speed_mps * most_s + SLACK_M; };

    return is_within(
               to.tracks_m - from.tracks_m,
               this->robot.maxTrackSpeedMps()) &&
           is_within(
               to.scoops_m - from.scoops_m,
               this->robot.maxTrencherSpeedMps()) &&
           is_within(
               to.belt_m - from.belt_m,
               this->robot.maxHopperBeltSpeedMps());
}

double HopperLoad::passedThroughL(const Travel& from, const Travel& to)
{
    // Out of the hole: what is ahead of it is as deep as the scoops are now
    if (std::abs(to.tracks_m - this->hole_at_m) >
        this->robot.hopper_lift.scoop_reach_m)
    {
        this->hole_depth_m = std::min(this->hole_depth_m, to.depth_m);
        this->hole_at_m = to.tracks_m;
    }

    const double before_m = this->hole_depth_m;
    this->hole_depth_m = std::max(before_m, to.depth_m);
    const double by_driving_m2 = std::max(to.tracks_m - from.tracks_m, 0.) *
                                 (from.depth_m + to.depth_m) / 2.;
    return this->holeL(this->hole_depth_m) - this->holeL(before_m) +
           by_driving_m2 * this->robot.trencher_width_m * LITRES_PER_M3;
}

/* Of what the ladder's lower wheel cuts when it goes straight down: a piece of a
 * circle. */
double HopperLoad::holeL(double depth_m) const
{
    const double reach_m = this->robot.hopper_lift.scoop_reach_m;
    const double round_m = std::min(depth_m, reach_m);
    const double above_m = reach_m - round_m;
    const double area_m2 =
        reach_m * reach_m * std::acos(above_m / reach_m) -
        above_m * std::sqrt(reach_m * reach_m - above_m * above_m) +
        (depth_m - round_m) * 2. * reach_m;
    return area_m2 * this->robot.trencher_width_m * LITRES_PER_M3;
}

void HopperLoad::fill(double kg)
{
    if (kg <= 0.)
    {
        return;
    }

    this->load_kg = std::min(
        this->load_kg + kg,
        this->robot.hopper_capacity_l * this->params.full_kg_per_l);
    this->moved_on_m = 0.;
}

/* The soil lies evenly along the belt, and falls off its end. */
void HopperLoad::unload(double belt_m)
{
    if (belt_m <= 0.)
    {
        return;
    }

    const double left_m = this->robot.hopper_length_m - this->moved_on_m;
    this->load_kg *= belt_m < left_m ? 1. - belt_m / left_m : 0.;
    this->moved_on_m =
        std::min(this->moved_on_m + belt_m, this->robot.hopper_length_m);
}

}  // namespace lance::control
