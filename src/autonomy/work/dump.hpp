// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Where to unload, and unloading there: hopper up, belt on, and away from the
// heap. It stands with its tail to the berm.

#pragma once

#include <optional>
#include <vector>

#include "autonomy/planner/planner.hpp"
#include "autonomy/task.hpp"


namespace lance::autonomy
{

struct DumpParams
{
    double lands_behind_m{0.63};
    double belt_m{1.3};
    double leave_m{0.35};
    double leave_speed_mps{0.15};
    double s_per_heap_m{200.};
    double s_per_lost_load{190.};

    void describe(ParamSet& set);
};

/* The spot in the berm's box that is easiest to get to and still low. Nothing if
 * the robot fits nowhere. On the map. */
std::optional<Pose2> chooseSpot(
    const Situation& now,
    const DumpParams& params,
    const Pace& pace,
    const PlannerParams& planner,
    const std::vector<Pose2>& failed);

class Dump : public Task
{
public:
    Dump(double time_limit_s, const DumpParams& params) :
        Task{TaskKind::Dump, time_limit_s},
        params{params}
    {
    }

public:
    Step step(const Situation& now) override;

protected:
    enum class Stage : uint8_t
    {
        Begin,
        Raising,
        Emptying,
        Leaving
    };

    void raise(const Situation& now, Step& step);
    void empty(const Situation& now, Step& step);
    void leave(const Situation& now, Step& step);

    double beltAtM(const Situation& now) const;

protected:
    const DumpParams& params;

    Stage stage{Stage::Begin};
    double belt_began_m{0.};
    double belt_moved_m{0.};  // where it was when it last moved
    double belt_moved_s{0.};
    std::optional<Pose2> left_from;
};

}  // namespace lance::autonomy
