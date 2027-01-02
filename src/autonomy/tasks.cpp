// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "autonomy/tasks.hpp"


namespace lance::autonomy
{

namespace
{

/* PLACEHOLDER: stands still, then fails. */
class MissingTask : public Task
{
public:
    using Task::Task;

    Step step(const Situation& now) override
    {
        if (this->began_s < 0.)
        {
            this->began_s = now.time_s;
        }

        Step step;
        step.stage = "placeholder";
        step.reason = "this task isn't ported yet";

        if (now.time_s - this->began_s > 2.)
        {
            step.progress = this->kind == TaskKind::Recover ? Progress::Done
                                                            : Progress::Failed;
        }

        return step;
    }

protected:
    double began_s{-1.};
};

/* The middle of the zone, looking away from the rest of the arena. PLACEHOLDER
 * for choosing a strip, which comes with digging. */
Pose2 placeToDig(const Arena& arena)
{
    const auto middleOf = [](const Zone& zone)
    {
        return Eigen::Vector2d{
            (zone.min_x_m + zone.max_x_m) / 2.,
            (zone.min_y_m + zone.max_y_m) / 2.};
    };
    const Eigen::Vector2d place = middleOf(arena.excavation);
    const Eigen::Vector2d away = place - middleOf(arena.whole);

    return {place.x(), place.y(), std::atan2(away.y(), away.x())};
}

class DriveToDig : public Task
{
public:
    DriveToDig(
        double time_limit_s,
        const RobotModel& robot,
        const DriveParams& params) :
        Task{TaskKind::DriveToDig, time_limit_s},
        navigator{robot, params}
    {
    }

    Step step(const Situation& now) override
    {
        if (!this->has_goal)
        {
            this->has_goal = true;
            this->navigator.goTo(placeToDig(now.arena));
        }

        return this->navigator.step(now);
    }

protected:
    Navigator navigator;
    bool has_goal{false};
};

}  // namespace


std::unique_ptr<Task> makeTask(
    TaskKind kind,
    double time_limit_s,
    const RobotModel& robot,
    const DriveParams& drive_params)
{
    if (kind == TaskKind::DriveToDig)
    {
        return std::make_unique<DriveToDig>(time_limit_s, robot, drive_params);
    }

    return std::make_unique<MissingTask>(kind, time_limit_s);
}

}  // namespace lance::autonomy
