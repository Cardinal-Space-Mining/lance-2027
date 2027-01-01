// Cardinal Space Mining Club, LANCE 2027. MIT license.

// A motor that is told to turn and doesn't. lance-2026 compared with a command
// that had just been cleared, so it never fired (#105): here the command that
// the motors got comes in as an argument.

#pragma once

#include "common/params.hpp"
#include "robot/robot_state.hpp"


namespace lance::control
{

struct StallParams
{
    double min_speed_share{0.2};
    double patience_s{0.5};
    double ignore_below_rps{5.};

    void describe(ParamSet& set);
};

class StallWatch
{
public:
    explicit StallWatch(const StallParams& params) : params{params} {}

public:
    void update(
        const MotorCommand& sent,
        const MotorState& state,
        double step_s);
    bool isStalled() const { return this->slow_s >= this->params.patience_s; }

protected:
    const StallParams& params;
    double slow_s{0.};
};

}  // namespace lance::control
