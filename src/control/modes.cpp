// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "control/modes.hpp"

#include <format>


namespace lance::control
{

void ModeParams::describe(ParamSet& set)
{
    set.add(
        "operator_timeout_s",
        this->operator_timeout_s,
        0.1,
        1.,
        "Teleop: stop when nothing came from mission control for this long");
    set.add(
        "autonomy_timeout_s",
        this->autonomy_timeout_s,
        0.1,
        1.,
        "Stop when autonomy hasn't sent a command for this long");
    set.add(
        "link_loss_limit_s",
        this->link_loss_limit_s,
        1.,
        900.,
        "Autonomy: how long to go on without mission control");
}

void ModeKeeper::hearOperator(const OperatorRequest& request, double now_s)
{
    this->request = request;
    this->operator_heard_s = now_s;

    if (request.stop)
    {
        this->mode = Mode::Stopped;
        return;
    }
    if (this->mode == Mode::Stopped)
    {
        if (!request.clear_stop)
        {
            return;
        }

        this->mode = Mode::Disabled;
        this->needs_new_choice = true;
    }
    if (this->needs_new_choice)
    {
        // The old wish is still in the message: it takes a "disabled" between
        if (request.mode == Mode::Disabled)
        {
            this->needs_new_choice = false;
        }

        return;
    }

    this->mode = request.mode;
}

void ModeKeeper::hearAutonomy(const RobotCommand& command, double now_s)
{
    this->autonomy_command = command;
    this->autonomy_heard_s = now_s;
}

Decision ModeKeeper::decide(double now_s)
{
    Decision decision;
    decision.mode = this->mode;

    if (this->mode == Mode::Stopped)
    {
        decision.reason = "stopped by the operator";
        return decision;
    }
    if (this->mode == Mode::Disabled)
    {
        return decision;
    }

    const double operator_age_s = now_s - this->operator_heard_s;
    const double autonomy_age_s = now_s - this->autonomy_heard_s;
    const bool is_autonomous = (this->mode == Mode::Autonomy);

    const double operator_limit_s = is_autonomous
                                        ? this->params.link_loss_limit_s
                                        : this->params.operator_timeout_s;

    if (operator_age_s > operator_limit_s)
    {
        decision.reason = std::format(
            "nothing from mission control for {:.1f} s",
            operator_age_s);
        return decision;
    }

    if (is_autonomous || this->request.is_assist_running)
    {
        decision.command_age_s = autonomy_age_s;

        if (autonomy_age_s > this->params.autonomy_timeout_s)
        {
            decision.reason = "autonomy sends no commands";
            return decision;
        }

        decision.source = Source::Autonomy;
        decision.command = this->autonomy_command;
        return decision;
    }

    decision.source = Source::Operator;
    decision.command = this->request.command;
    decision.command_age_s = operator_age_s;
    return decision;
}

}  // namespace lance::control
