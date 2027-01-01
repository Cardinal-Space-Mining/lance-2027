// Cardinal Space Mining Club, LANCE 2027. MIT license.

// The Xbox controller: the only place that knows which button does what. It
// turns presses into an OperatorInput for the robot and a ViewCommand for the
// screen; nothing behind it ever sees a button.
//
// A DRAFT for the drivers to change. docs/reference/controls.md is made from
// BINDINGS below.

#pragma once

#include <array>
#include <cstdint>
#include <string_view>

#include "robot/robot_state.hpp"


namespace lance::station
{

/* In the order of SDL's game controller, which ROS's game_controller_node
 * keeps on every OS. */
enum class Button : int
{
    A = 0,
    B,
    X,
    Y,
    Back,
    Guide,
    Start,
    LeftStick,
    RightStick,
    LeftBumper,
    RightBumper,
    Up,
    Down,
    Left,
    Right,
    Count
};

struct Pad
{
    std::array<bool, static_cast<size_t>(Button::Count)> is_down{};
    double left_x{0.};  // right is positive
    double left_y{0.};  // up is positive
    double right_x{0.};
    double right_y{0.};
    double left_trigger{0.};  // 0 to 1
    double right_trigger{0.};

    bool isDown(Button button) const
    {
        return this->is_down[static_cast<size_t>(button)];
    }
};

struct Binding
{
    std::string_view input;
    std::string_view alone;
    std::string_view with_guide;
};

// clang-format off
inline constexpr std::array<Binding, 17> BINDINGS{{
    // input, alone, with Guide held
    {"B", "**Software e-stop**, in every mode", "the same"},
    {"Guide (held)", "Second layer: the column on the right", ""},
    {"A", "End the running assist", "Disabled"},
    {"X", "", "Autonomy"},
    {"Y", "Next page of telemetry", "Teleop"},
    {"Start", "Assisted unloading", "Clear the e-stop"},
    {"Back", "Assisted digging", "Help on the screen"},
    {"Left stick", "Drive and turn", "Move the target"},
    {"Left stick, click", "Speed: slow, normal, fast", "Drive to the target"},
    {"Right stick, up and down", "Hopper up and down", ""},
    {"Right stick, left and right", "", "Turn the target"},
    {"Right stick, click", "Camera back behind the robot", "Next camera"},
    {"Right trigger", "Scoops dig", ""},
    {"Left trigger", "Hopper belt unloads", ""},
    {"Right bumper (held)", "Scoops run backwards", ""},
    {"Left bumper (held)", "Hopper belt runs backwards", ""},
    {"D-pad", "Camera: turn and zoom", "Camera: move across"},
}};
// clang-format on

enum class RequestedMode : uint8_t
{
    Disabled = 0,
    Teleop = 1,
    Autonomy = 2
};

enum class Assist : uint8_t
{
    None = 0,
    DriveTo = 1,
    Dig = 2,
    Dump = 3
};

enum class ViewAction : uint8_t
{
    None = 0,
    NextCamera = 1,
    ResetCamera = 2,
    NextPage = 3,
    ToggleHelp = 4
};

struct OperatorIntent
{
    RequestedMode mode{RequestedMode::Disabled};
    bool stop{false};
    bool clear_stop{false};
    RobotCommand command;
    Assist assist{Assist::None};
    Pose2 target;
};

struct ViewIntent
{
    double orbit{0.};
    double zoom{0.};
    double pan_x{0.};
    double pan_y{0.};
    ViewAction action{ViewAction::None};
};

class Controls
{
public:
    explicit Controls(const RobotModel& robot) : robot{robot} {}

public:
    void update(const Pad& pad, double step_s);

    /* No controller: stop asking for anything, keep the mode. */
    void letGo();

    const OperatorIntent& intent() const { return this->operator_intent; }
    const ViewIntent& view() const { return this->view_intent; }

protected:
    bool isPressed(const Pad& pad, Button button) const;
    void chooseMode(const Pad& pad);
    void drive(const Pad& pad);
    void moveTarget(const Pad& pad, double step_s);
    void lookAround(const Pad& pad, bool has_guide);

protected:
    const RobotModel& robot;
    Pad last;
    int speed_step{1};
    OperatorIntent operator_intent;
    ViewIntent view_intent;
};

}  // namespace lance::station
