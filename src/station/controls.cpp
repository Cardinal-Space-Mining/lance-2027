// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "station/controls.hpp"

#include <cmath>


namespace lance::station
{

namespace
{

constexpr std::array<double, 3> SPEED_SHARES{0.3, 0.7, 1.0};
constexpr double DEADZONE = 0.1;
constexpr double HOPPER_RATE_RADPS = 0.05;
constexpr double TARGET_SPEED_MPS = 1.;
constexpr double TARGET_TURN_RADPS = 1.5;

/* Zero near the middle, then from zero on: no jump at the edge. */
double soften(double value)
{
    const double size = std::abs(value);
    return size < DEADZONE
               ? 0.
               : std::copysign((size - DEADZONE) / (1. - DEADZONE), value);
}

}  // namespace


void Controls::update(const Pad& pad, double step_s)
{
    const bool has_guide = pad.isDown(Button::Guide);

    this->operator_intent.stop = pad.isDown(Button::B);
    this->operator_intent.clear_stop = false;
    this->operator_intent.command = {};

    if (has_guide)
    {
        this->chooseMode(pad);
        this->moveTarget(pad, step_s);
    }
    else
    {
        this->drive(pad);
    }

    this->lookAround(pad, has_guide);

    if (this->operator_intent.stop)
    {
        this->operator_intent.mode = RequestedMode::Disabled;
        this->operator_intent.assist = Assist::None;
        this->operator_intent.command = {};
    }

    this->last = pad;
}

void Controls::letGo()
{
    this->operator_intent.command = {};
    this->operator_intent.clear_stop = false;
    this->view_intent = {};
    this->last = {};
}

bool Controls::isPressed(const Pad& pad, Button button) const
{
    return pad.isDown(button) && !this->last.isDown(button);
}

void Controls::chooseMode(const Pad& pad)
{
    OperatorIntent& intent = this->operator_intent;

    if (this->isPressed(pad, Button::A))
    {
        intent.mode = RequestedMode::Disabled;
        intent.assist = Assist::None;
    }
    if (this->isPressed(pad, Button::Y))
    {
        intent.mode = RequestedMode::Teleop;
    }
    if (this->isPressed(pad, Button::X))
    {
        intent.mode = RequestedMode::Autonomy;
        intent.assist = Assist::None;
    }

    intent.clear_stop = pad.isDown(Button::Start);

    if (this->isPressed(pad, Button::LeftStick))
    {
        intent.assist = Assist::DriveTo;
    }
}

void Controls::drive(const Pad& pad)
{
    OperatorIntent& intent = this->operator_intent;

    if (this->isPressed(pad, Button::A))
    {
        intent.assist = Assist::None;
    }
    if (this->isPressed(pad, Button::Back))
    {
        intent.assist = Assist::Dig;
    }
    if (this->isPressed(pad, Button::Start))
    {
        intent.assist = Assist::Dump;
    }
    if (this->isPressed(pad, Button::LeftStick))
    {
        this->speed_step =
            (this->speed_step + 1) % static_cast<int>(SPEED_SHARES.size());
    }

    const double speed_share = SPEED_SHARES[this->speed_step];
    RobotCommand& command = intent.command;
    command.drive_speed_mps =
        soften(pad.left_y) * speed_share * this->robot.maxTrackSpeedMps();
    command.turn_rate_radps =
        -soften(pad.left_x) * speed_share * this->robot.maxTurnRateRadps();
    command.trencher_speed_mps = pad.right_trigger *
                                 this->robot.maxTrencherSpeedMps() *
                                 (pad.isDown(Button::RightBumper) ? -1. : 1.);
    command.hopper_belt_speed_mps = pad.left_trigger *
                                    this->robot.maxHopperBeltSpeedMps() *
                                    (pad.isDown(Button::LeftBumper) ? -1. : 1.);
    const double lift = soften(pad.right_y);
    command.hopper_mode = lift == 0. ? HopperMode::Hold : HopperMode::Rate;
    command.hopper_value = lift * HOPPER_RATE_RADPS;
}

void Controls::moveTarget(const Pad& pad, double step_s)
{
    Pose2& target = this->operator_intent.target;
    target.x_m += soften(pad.left_y) * TARGET_SPEED_MPS * step_s;
    target.y_m -= soften(pad.left_x) * TARGET_SPEED_MPS * step_s;
    target.heading_rad = wrapAngle(
        target.heading_rad - soften(pad.right_x) * TARGET_TURN_RADPS * step_s);
}

void Controls::lookAround(const Pad& pad, bool has_guide)
{
    const double across = pad.isDown(Button::Right) - pad.isDown(Button::Left);
    const double along = pad.isDown(Button::Up) - pad.isDown(Button::Down);

    ViewIntent& view = this->view_intent;
    view = {};
    (has_guide ? view.pan_x : view.orbit) = across;
    (has_guide ? view.pan_y : view.zoom) = along;

    if (this->isPressed(pad, Button::RightStick))
    {
        view.action =
            has_guide ? ViewAction::NextCamera : ViewAction::ResetCamera;
    }
    else if (this->isPressed(pad, Button::Y) && !has_guide)
    {
        view.action = ViewAction::NextPage;
    }
    else if (this->isPressed(pad, Button::Back) && has_guide)
    {
        view.action = ViewAction::ToggleHelp;
    }
}

}  // namespace lance::station
