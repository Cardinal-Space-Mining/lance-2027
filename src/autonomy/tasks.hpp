// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Makes the real tasks. What each has to do, and what it is ported from, is in
// README.md. Those that aren't there yet say so and fail, which shows the
// mission's recoveries at work.

#pragma once

#include "autonomy/follower/navigator.hpp"
#include "autonomy/localize.hpp"
#include "autonomy/recover.hpp"
#include "autonomy/task.hpp"


namespace lance::autonomy
{

struct TaskParams
{
    LocalizeParams localize;
    RecoverParams recover;
    DriveParams drive;

    void describe(ParamSet& set);
};

std::unique_ptr<Task> makeTask(
    TaskKind kind,
    double time_limit_s,
    const RobotModel& robot,
    const TaskParams& params);

}  // namespace lance::autonomy
