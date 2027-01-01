// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Who may move the robot. Small on purpose, and the best tested code here:
// everything else may fail as long as this works.

#pragma once

#include <cstdint>
#include <string>

#include "common/params.hpp"
#include "robot/robot_state.hpp"


namespace lance::control
{

enum class Mode : uint8_t
{
    Disabled = 0,
    Teleop = 1,
    Autonomy = 2,
    Stopped = 3
};

enum class Source : uint8_t
{
    Nobody = 0,
    Operator = 1,
    Autonomy = 2
};

struct ModeParams
{
    double operator_timeout_s{0.25};
    double autonomy_timeout_s{0.30};
    double link_loss_limit_s{60.};

    void describe(ParamSet& set);
};

/* What the operator last asked for. */
struct OperatorRequest
{
    Mode mode{Mode::Disabled};
    bool stop{false};
    bool clear_stop{false};
    bool is_assist_running{false};  // autonomy drives, but in teleop
    RobotCommand command;
};

struct Decision
{
    Mode mode{Mode::Disabled};
    Source source{Source::Nobody};
    RobotCommand command;
    double command_age_s{0.};
    std::string reason;
};

/* Rules, in order:
 *  1. A stop wins over everything and stays. It takes clear_stop, without
 *     stop, and then a new choice of mode to move again.
 *  2. In teleop, a silent operator stops the robot after 0.25 s.
 *  3. In autonomy the robot needs nothing from mission control, so a lost link
 *     doesn't stop it at once. After link_loss_limit_s it does.
 *  4. Autonomy that falls silent stops the robot. */
class ModeKeeper
{
public:
    explicit ModeKeeper(const ModeParams& params) : params{params} {}

public:
    void hearOperator(const OperatorRequest& request, double now_s);
    void hearAutonomy(const RobotCommand& command, double now_s);
    Decision decide(double now_s);

protected:
    static constexpr double NEVER_S = -1e9;

    const ModeParams& params;

    Mode mode{Mode::Disabled};
    bool needs_new_choice{false};  // after a stop: back to Disabled first
    OperatorRequest request;
    RobotCommand autonomy_command;
    double operator_heard_s{NEVER_S};
    double autonomy_heard_s{NEVER_S};
};

}  // namespace lance::control
