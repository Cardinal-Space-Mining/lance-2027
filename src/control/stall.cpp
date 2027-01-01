// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "control/stall.hpp"

#include <cmath>


namespace lance::control
{

void StallParams::describe(ParamSet& set)
{
    set.add(
        "min_speed_share",
        this->min_speed_share,
        0.,
        1.,
        "Slower than this share of the command counts as stalled");
    set.add(
        "patience_s",
        this->patience_s,
        0.1,
        5.,
        "For this long, before it is called a stall");
    set.add(
        "ignore_below_rps",
        this->ignore_below_rps,
        0.,
        50.,
        "Commands slower than this (motor turns) are never a stall");
}

void StallWatch::update(
    const MotorCommand& sent,
    const MotorState& state,
    double step_s)
{
    const bool should_turn =
        sent.mode == MotorMode::Velocity &&
        std::abs(sent.value) > this->params.ignore_below_rps;
    const bool is_slow = state.velocity_rps * std::copysign(1., sent.value) <
                         std::abs(sent.value) * this->params.min_speed_share;
    this->slow_s = (should_turn && is_slow) ? this->slow_s + step_s : 0.;
}

}  // namespace lance::control
