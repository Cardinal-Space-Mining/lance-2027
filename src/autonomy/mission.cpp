// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "autonomy/mission.hpp"

#include <format>

#include "common/log.hpp"


namespace lance::autonomy
{

const char* toText(TaskKind kind)
{
    constexpr const char* NAMES[] = {
        "idle",
        "localize",
        "drive to dig",
        "dig",
        "drive to dump",
        "dump",
        "recover"};
    return NAMES[static_cast<int>(kind)];
}

void MissionParams::describe(ParamSet& set)
{
#define ADD_LIMIT(name, what)                                 \
    set.add(#name, this->name, 5., 600., "Time limit: " what)
    ADD_LIMIT(localize_limit_s, "finding the boards at the start");
    ADD_LIMIT(drive_limit_s, "one way across the field");
    ADD_LIMIT(dig_limit_s, "filling the hopper");
    ADD_LIMIT(dump_limit_s, "emptying it");
    ADD_LIMIT(recover_limit_s, "one attempt to get free");
#undef ADD_LIMIT
    set.add(
        "worth_going_kg",
        this->worth_going_kg,
        0.,
        60.,
        "With less than this after a strip it digs another one");
}

Mission::Mission(const MissionParams& params, TaskMaker make_task) :
    params{params},
    make_task{std::move(make_task)}
{
}

void Mission::start(const Situation& now)
{
    this->is_assist = false;
    this->begin(firstTaskFor(now), now);
}

void Mission::startOnly(TaskKind kind, const Situation& now)
{
    this->is_assist = true;
    this->begin(kind, now);
}

void Mission::cancel()
{
    this->task.reset();
    this->interrupted = TaskKind::Idle;
}

Step Mission::step(const Situation& now)
{
    if (!this->task)
    {
        return {.progress = Progress::Done};
    }

    Step step = this->task->step(now);
    if (step.progress == Progress::Running &&
        this->taskTimeS(now) > this->task->time_limit_s)
    {
        step.progress = Progress::Failed;
        step.reason = "out of time";
    }
    if (step.progress == Progress::Running)
    {
        return step;
    }

    step.command = {};  // stand still while changing over
    const TaskKind ended = this->task->kind;
    LOG_INFO(
        "mission",
        "{} {} after {:.0f} s{}{}",
        toText(ended),
        step.progress == Progress::Done ? "done" : "failed",
        this->taskTimeS(now),
        step.reason.empty() ? "" : ": ",
        step.reason);

    if (this->is_assist)
    {
        this->cancel();
    }
    else if (ended == TaskKind::Recover)
    {
        // Whether it helped shows in the next attempt
        this->begin(this->interrupted, now);
    }
    else if (step.progress == Progress::Failed)
    {
        this->interrupted = ended;
        this->num_recoveries++;
        this->begin(TaskKind::Recover, now);
    }
    else
    {
        this->num_cycles += (ended == TaskKind::Dump);
        this->begin(this->taskAfter(ended, now), now);
    }

    return step;
}

TaskKind Mission::currentTask() const
{
    return this->task ? this->task->kind : TaskKind::Idle;
}

double Mission::taskTimeS(const Situation& now) const
{
    return this->task ? now.time_s - this->task_began_s : 0.;
}

double Mission::taskLimitS() const
{
    return this->task ? this->task->time_limit_s : 0.;
}

TaskKind Mission::firstTaskFor(const Situation& now)
{
    constexpr double LOADED_KG = 10.;

    if (!now.pose.is_aligned)
    {
        return TaskKind::Localize;
    }

    const Pose2 place =
        toPose2(now.pose.map_from_odom * now.pose.odom_from_base);

    if (now.hopper_load_kg < LOADED_KG)
    {
        return TaskKind::DriveToDig;
    }

    return now.arena.construction.contains(place.x_m, place.y_m)
               ? TaskKind::Dump
               : TaskKind::DriveToDump;
}

TaskKind Mission::taskAfter(TaskKind kind, const Situation& now)
{
    constexpr int MAX_STRIPS = 3;

    switch (kind)
    {
        case TaskKind::DriveToDig:
            return TaskKind::Dig;
        case TaskKind::Dig:
            this->num_strips++;
            return now.hopper_load_kg < this->params.worth_going_kg &&
                           this->num_strips < MAX_STRIPS
                       ? TaskKind::DriveToDig
                       : TaskKind::DriveToDump;
        case TaskKind::DriveToDump:
            return TaskKind::Dump;
        case TaskKind::Dump:
            this->num_strips = 0;
            return TaskKind::DriveToDig;
        default:
            return TaskKind::DriveToDig;
    }
}

double Mission::limitOf(TaskKind kind) const
{
    switch (kind)
    {
        case TaskKind::Localize:
            return this->params.localize_limit_s;
        case TaskKind::Dig:
            return this->params.dig_limit_s;
        case TaskKind::Dump:
            return this->params.dump_limit_s;
        case TaskKind::Recover:
            return this->params.recover_limit_s;
        default:
            return this->params.drive_limit_s;
    }
}

void Mission::begin(TaskKind kind, const Situation& now)
{
    this->task = this->make_task(kind, this->limitOf(kind));
    this->task_began_s = now.time_s;
    LOG_INFO("mission", "now: {}", toText(kind));
}

}  // namespace lance::autonomy
