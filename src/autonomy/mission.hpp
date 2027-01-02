// Cardinal Space Mining Club, LANCE 2027. MIT license.

// The order of the work, and what happens when a task fails.
//
//   Localize ─► DriveToDig ─► Dig ─► DriveToDump ─► Dump ─┐
//                   ▲                                     │
//                   └─────────────────────────────────────┘
//   any of them, failed or out of time ─► Recover ─► the same task again

#pragma once

#include <functional>
#include <memory>

#include "autonomy/task.hpp"
#include "common/params.hpp"


namespace lance::autonomy
{

struct MissionParams
{
    double localize_limit_s{60.};
    double drive_limit_s{110.};
    double dig_limit_s{170.};
    double dump_limit_s{50.};
    double recover_limit_s{20.};
    double worth_going_kg{25.};

    void describe(ParamSet& set);
};

using TaskMaker =
    std::function<std::unique_ptr<Task>(TaskKind, double time_limit_s)>;

class Mission
{
public:
    Mission(const MissionParams& params, TaskMaker make_task);

public:
    /* Starts where the situation says: loaded and across the field means dump,
     * not localize. So a driver can hand over anywhere. */
    void start(const Situation& now);
    void startOnly(TaskKind kind, const Situation& now);  // an assist
    void cancel();
    Step step(const Situation& now);

public:
    TaskKind currentTask() const;
    double taskTimeS(const Situation& now) const;
    double taskLimitS() const;
    int numCycles() const { return this->num_cycles; }
    int numRecoveries() const { return this->num_recoveries; }

protected:
    static TaskKind firstTaskFor(const Situation& now);
    TaskKind taskAfter(TaskKind kind, const Situation& now);
    double limitOf(TaskKind kind) const;
    void begin(TaskKind kind, const Situation& now);

protected:
    const MissionParams& params;
    TaskMaker make_task;

    std::unique_ptr<Task> task;
    TaskKind interrupted{TaskKind::Idle};  // to take up again after recovering
    bool is_assist{false};
    double task_began_s{0.};
    int num_cycles{0};
    int num_recoveries{0};
    int num_strips{0};  // for the load on board
};

}  // namespace lance::autonomy
