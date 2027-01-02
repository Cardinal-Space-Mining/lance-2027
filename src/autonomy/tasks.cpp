// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "autonomy/tasks.hpp"

#include <functional>
#include <optional>
#include <stdexcept>


namespace lance::autonomy
{

namespace
{

/* Goes to where the work is. What the ground is like shows on the way, so a place
 * without a way to it is left out, and the next best taken. */
class DriveToWork : public Task
{
public:
    /* The best place on the map, without those that failed. */
    using Choose = std::function<std::optional<Pose2>(
        const Situation&,
        const std::vector<Pose2>& failed)>;

public:
    DriveToWork(
        TaskKind kind,
        double time_limit_s,
        const RobotModel& robot,
        const DriveParams& params,
        Choose choose) :
        Task{kind, time_limit_s},
        choose{std::move(choose)},
        navigator{robot, params}
    {
    }

    Step step(const Situation& now) override
    {
        if (!this->goal && !now.terrain)
        {
            return {.stage = "waiting", .reason = "no terrain yet"};
        }
        if (!this->goal)
        {
            this->goal = this->choose(now, this->failed);

            if (!this->goal)
            {
                return {
                    .progress = Progress::Failed,
                    .stage = "choosing a place",
                    .reason = "there is no place where it fits"};
            }

            this->navigator.goTo(*this->goal);
        }

        Step step = this->navigator.step(now);
        if (step.progress == Progress::Failed && !this->navigator.isStuck())
        {
            this->failed.push_back(*this->goal);
            this->goal.reset();
            step.progress = Progress::Running;
            step.command = {};
            step.reason += ", so another place";
        }

        return step;
    }

protected:
    const Choose choose;
    Navigator navigator;
    std::vector<Pose2> failed;
    std::optional<Pose2> goal;
};

std::unique_ptr<Task> driveToDig(
    double time_limit_s,
    const RobotModel& robot,
    const TaskParams& p)
{
    const auto choose =
        [&p](const Situation& now, const std::vector<Pose2>& failed)
    {
        const Strips strips{now, p.dig, p.drive.pace, p.drive.planner};
        const std::optional<Strip> strip = strips.best(failed);
        return strip ? std::optional{strip->start} : std::nullopt;
    };

    return std::make_unique<DriveToWork>(
        TaskKind::DriveToDig,
        time_limit_s,
        robot,
        p.drive,
        choose);
}

std::unique_ptr<Task> driveToDump(
    double time_limit_s,
    const RobotModel& robot,
    const TaskParams& p)
{
    const auto choose =
        [&p](const Situation& now, const std::vector<Pose2>& failed)
    { return chooseSpot(now, p.dump, p.drive.pace, p.drive.planner, failed); };

    return std::make_unique<DriveToWork>(
        TaskKind::DriveToDump,
        time_limit_s,
        robot,
        p.drive,
        choose);
}

}  // namespace


void TaskParams::describe(ParamSet& set)
{
    set.addGroup("localize", this->localize);
    set.addGroup("recover", this->recover);
    set.addGroup("drive", this->drive);
    set.addGroup("dig", this->dig);
    set.addGroup("dump", this->dump);
}

std::unique_ptr<Task> makeTask(
    TaskKind kind,
    double time_limit_s,
    const RobotModel& robot,
    const TaskParams& params)
{
    switch (kind)
    {
        case TaskKind::Localize:
            return std::make_unique<Localize>(time_limit_s, params.localize);
        case TaskKind::Recover:
            return std::make_unique<Recover>(
                time_limit_s,
                robot,
                params.recover);
        case TaskKind::DriveToDig:
            return driveToDig(time_limit_s, robot, params);
        case TaskKind::Dig:
            return std::make_unique<Dig>(
                time_limit_s,
                params.dig,
                params.drive);
        case TaskKind::DriveToDump:
            return driveToDump(time_limit_s, robot, params);
        case TaskKind::Dump:
            return std::make_unique<Dump>(time_limit_s, params.dump);
        case TaskKind::Idle:
            break;
    }

    throw std::logic_error{"nothing to do isn't a task"};
}

}  // namespace lance::autonomy
