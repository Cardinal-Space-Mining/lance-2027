// Cardinal Space Mining Club, LANCE 2027. MIT license.

// The only program that commands the motors. It needs nothing but the
// operator's input to drive in teleop: no LiDAR, no perception, no autonomy.

#include <lance_msgs/msg/autonomy_state.hpp>
#include <lance_msgs/msg/control_state.hpp>
#include <lance_msgs/msg/operator_input.hpp>

#include "common/log.hpp"
#include "common/profile.hpp"
#include "common/ros/convert.hpp"
#include "common/ros/node_base.hpp"
#include "control/hopper_load.hpp"
#include "control/modes.hpp"
#include "control/motor_mapping.hpp"
#include "control/stall.hpp"


namespace lance
{

using AutonomyStateMsg = lance_msgs::msg::AutonomyState;
using ControlStateMsg = lance_msgs::msg::ControlState;
using OperatorInputMsg = lance_msgs::msg::OperatorInput;


class ControlNode : public NodeBase
{
public:
    ControlNode() : NodeBase{"control"}
    {
        ParamSet set;
        set.addGroup("modes", this->mode_params);
        set.addGroup("mapping", this->mapping_params);
        set.addGroup("stall", this->stall_params);
        set.addGroup("hopper", this->hopper_params);
        this->loadParams(set);

        this->commands_pub = this->create_publisher<MotorCommandsMsg>(
            topics::MOTOR_COMMANDS,
            topics::newest());
        this->state_pub = this->create_publisher<ControlStateMsg>(
            topics::CONTROL_STATE,
            topics::newest());
        this->operator_sub = this->create_subscription<OperatorInputMsg>(
            topics::OPERATOR_INPUT,
            topics::newest(),
            [this](const OperatorInputMsg& msg) { this->hearOperator(msg); });
        this->autonomy_sub = this->create_subscription<AutonomyStateMsg>(
            topics::AUTONOMY_STATE,
            topics::newest(),
            [this](const AutonomyStateMsg& msg)
            {
                this->keeper.hearAutonomy(
                    fromMsg(msg.command),
                    this->now().seconds());
            });
        this->motors_sub = this->create_subscription<MotorStatesMsg>(
            topics::MOTOR_STATES,
            topics::newest(),
            [this](const MotorStatesMsg& msg)
            {
                this->motors = fromMsg(msg);
                this->hopper_load.update(this->motors);
            });
        this->timer = this->every(STEP_S, [this]() { this->step(); });
    }

protected:
    static constexpr double STEP_S = 0.05;
    static constexpr int VALID_FOR_MS = 150;      // three steps
    static constexpr double ELECTRONICS_W = 35.;  // computer, LiDAR: estimate

    void hearOperator(const OperatorInputMsg& msg)
    {
        control::OperatorRequest request;
        request.mode = static_cast<control::Mode>(msg.requested_mode);
        request.stop = msg.stop;
        request.clear_stop = msg.clear_stop;
        request.is_assist_running = msg.assist != OperatorInputMsg::ASSIST_NONE;
        request.command = fromMsg(msg.command);
        this->keeper.hearOperator(request, this->now().seconds());
    }

    void step()
    {
        PROFILE_SCOPE("control/step");
        this->left_watch.update(
            this->sent[TRACK_LEFT],
            this->motors.motors[TRACK_LEFT],
            STEP_S);
        this->right_watch.update(
            this->sent[TRACK_RIGHT],
            this->motors.motors[TRACK_RIGHT],
            STEP_S);
        this->trencher_watch.update(
            this->sent[TRENCHER],
            this->motors.motors[TRENCHER],
            STEP_S);

        const control::Decision decision =
            this->keeper.decide(this->now().seconds());
        this->sent =
            decision.source == control::Source::Nobody
                ? this->mapping.stop()
                : this->mapping.map(decision.command, this->motors, STEP_S);

        MotorCommandsMsg commands = toMsg(this->sent);
        commands.header.stamp = this->now();
        commands.valid_for_ms = VALID_FOR_MS;
        this->commands_pub->publish(commands);

        this->publishState(decision);
    }

    void publishState(const control::Decision& decision)
    {
        double power_w = ELECTRONICS_W;

        for (const MotorState& motor : this->motors.motors)
        {
            power_w += motor.supply_current_a * this->motors.bus_voltage_v;
        }

        this->energy_wh += power_w * STEP_S / 3600.;

        ControlStateMsg msg;
        msg.header.stamp = this->now();
        msg.mode = static_cast<uint8_t>(decision.mode);
        msg.in_command = static_cast<uint8_t>(decision.source);
        msg.reason = decision.reason;
        msg.command_age_s = static_cast<float>(decision.command_age_s);
        msg.is_left_track_stalled = this->left_watch.isStalled();
        msg.is_right_track_stalled = this->right_watch.isStalled();
        msg.is_trencher_stalled = this->trencher_watch.isStalled();
        msg.hopper_angle_rad =
            static_cast<float>(hopperAngle(this->robot, this->motors));
        msg.hopper_load_kg = static_cast<float>(this->hopper_load.loadKg());
        msg.energy_used_wh = static_cast<float>(this->energy_wh);
        this->state_pub->publish(msg);

        this->setStatus(
            decision.reason.empty() ? Health::Ok : Health::Warning,
            decision.reason.empty() ? "" : "stopped, see control state");
    }

protected:
    control::ModeParams mode_params;
    control::MappingParams mapping_params;
    control::StallParams stall_params;
    control::HopperParams hopper_params;
    control::ModeKeeper keeper{mode_params};
    control::MotorMapping mapping{this->robot, mapping_params};
    control::StallWatch left_watch{stall_params};
    control::StallWatch right_watch{stall_params};
    control::StallWatch trencher_watch{stall_params};
    control::HopperLoad hopper_load{this->robot, hopper_params};

    MotorStates motors;
    MotorCommands sent;
    double energy_wh{0.};

    rclcpp::Publisher<MotorCommandsMsg>::SharedPtr commands_pub;
    rclcpp::Publisher<ControlStateMsg>::SharedPtr state_pub;
    rclcpp::Subscription<OperatorInputMsg>::SharedPtr operator_sub;
    rclcpp::Subscription<AutonomyStateMsg>::SharedPtr autonomy_sub;
    rclcpp::Subscription<MotorStatesMsg>::SharedPtr motors_sub;
    rclcpp::TimerBase::SharedPtr timer;
};

}  // namespace lance

int main(int argc, char** argv)
{
    return lance::runNode<lance::ControlNode>(argc, argv);
}
