// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Getting free, the cheapest way first: straight back out on its own tracks, then
// straight ahead. Never turning: that is how it dug itself in. Whether it helped
// shows when the interrupted task goes on.

#pragma once

#include "autonomy/follower/stuck.hpp"
#include "autonomy/task.hpp"
#include "common/params.hpp"


namespace lance::autonomy
{

struct RecoverParams
{
    double speed_mps{0.25};
    double distance_m{0.5};

    void describe(ParamSet& set);
};

class Recover : public Task
{
public:
    Recover(
        double time_limit_s,
        const RobotModel& robot,
        const RecoverParams& params) :
        Task{TaskKind::Recover, time_limit_s},
        robot{robot},
        params{params}
    {
    }

public:
    Step step(const Situation& now) override;

protected:
    enum class Try
    {
        None,
        Back,
        Ahead,
        GiveUp
    };

protected:
    /* Begins the next try that has room for it. */
    void tryNext(const Situation& now, const Pose2& robot_at);
    /* How far nothing that it knows of is in the way, back or ahead. */
    double roomFor(Try attempt, const Situation& now, const Pose2& robot_at)
        const;

protected:
    const RobotModel& robot;
    const RecoverParams& params;

    Try attempt{Try::None};
    Pose2 from;  // where this try began
    double way_m{0.};
    StuckWatch watch;
};

}  // namespace lance::autonomy
