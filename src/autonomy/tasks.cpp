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

}  // namespace


std::unique_ptr<Task> makeTask(TaskKind kind, double time_limit_s)
{
    return std::make_unique<MissingTask>(kind, time_limit_s);
}

}  // namespace lance::autonomy
