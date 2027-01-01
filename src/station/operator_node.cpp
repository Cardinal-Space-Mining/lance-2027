// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Mission control's side of the controller: reads it, sends the robot what the
// operator wants, tells the dashboard where to look, and works out energy,
// bandwidth and score from what comes back.

#include <sensor_msgs/msg/joy.hpp>

#include <lance_msgs/msg/autonomy_state.hpp>
#include <lance_msgs/msg/control_state.hpp>
#include <lance_msgs/msg/link_stats.hpp>
#include <lance_msgs/msg/operator_input.hpp>
#include <lance_msgs/msg/run_stats.hpp>
#include <lance_msgs/msg/view_command.hpp>

#include "common/ros/convert.hpp"
#include "common/ros/node_base.hpp"
#include "station/controls.hpp"
#include "station/score.hpp"


namespace lance
{

using AutonomyStateMsg = lance_msgs::msg::AutonomyState;
using ControlStateMsg = lance_msgs::msg::ControlState;
using LinkStatsMsg = lance_msgs::msg::LinkStats;
using OperatorInputMsg = lance_msgs::msg::OperatorInput;
using RunStatsMsg = lance_msgs::msg::RunStats;
using ViewCommandMsg = lance_msgs::msg::ViewCommand;
using JoyMsg = sensor_msgs::msg::Joy;

class OperatorNode : public NodeBase
{
public:
    OperatorNode() : NodeBase{"operator"}
    {
        this->input_pub = this->create_publisher<OperatorInputMsg>(
            topics::OPERATOR_INPUT,
            topics::newest());
        this->view_pub = this->create_publisher<ViewCommandMsg>(
            topics::STATION_VIEW,
            topics::every());
        this->stats_pub = this->create_publisher<RunStatsMsg>(
            topics::STATION_STATS,
            topics::newest());

        this->joy_sub = this->create_subscription<JoyMsg>(
            "/joy",
            topics::every(),
            [this](const JoyMsg& msg) { this->takeJoy(msg); });
        this->control_sub = this->create_subscription<ControlStateMsg>(
            topics::CONTROL_STATE,
            topics::newest(),
            [this](const ControlStateMsg& msg) { this->control = msg; });
        this->autonomy_sub = this->create_subscription<AutonomyStateMsg>(
            topics::AUTONOMY_STATE,
            topics::newest(),
            [this](const AutonomyStateMsg& msg) { this->autonomy = msg; });
        this->link_sub = this->create_subscription<LinkStatsMsg>(
            topics::STATION_LINK,
            topics::newest(),
            [this](const LinkStatsMsg& msg)
            {
                this->kbit_used +=
                    msg.down_kbps + msg.up_kbps;  // once a second
            });

        this->input_timer =
            this->every(STEP_S, [this]() { this->sendInput(); });
        this->stats_timer = this->every(1., [this]() { this->sendStats(); });
    }

protected:
    static constexpr double STEP_S = 0.05;

    void takeJoy(const JoyMsg& msg)
    {
        // game_controller_node: left and up are positive, so a pressed trigger
        // counts down from 0 to -1
        if (msg.axes.size() < 6)
        {
            return;
        }

        this->pad.left_x = -msg.axes[0];
        this->pad.left_y = msg.axes[1];
        this->pad.right_x = -msg.axes[2];
        this->pad.right_y = msg.axes[3];
        this->pad.left_trigger = -msg.axes[4];
        this->pad.right_trigger = -msg.axes[5];
        for (size_t i = 0;
             i < std::min(this->pad.is_down.size(), msg.buttons.size());
             i++)
        {
            this->pad.is_down[i] = msg.buttons[i] != 0;
        }

        this->joy_heard_s = this->now().seconds();
    }

    void sendInput()
    {
        const bool has_controller =
            this->now().seconds() - this->joy_heard_s < 0.5;
        if (has_controller)
        {
            this->controls.update(this->pad, STEP_S);
            this->setStatus(Health::Ok);
        }
        else
        {
            this->controls.letGo();
            this->setStatus(Health::Warning, "no controller");
        }

        const station::OperatorIntent& intent = this->controls.intent();
        OperatorInputMsg input;
        input.header.stamp = this->now();
        input.sequence = this->sequence++;
        input.requested_mode = static_cast<uint8_t>(intent.mode);
        input.stop = intent.stop;
        input.clear_stop = intent.clear_stop;
        input.command = toMsg(intent.command);
        input.assist = static_cast<uint8_t>(intent.assist);
        input.target = toMsg(intent.target);
        this->input_pub->publish(input);

        const station::ViewIntent& look = this->controls.view();
        ViewCommandMsg view;
        view.orbit = static_cast<float>(look.orbit);
        view.zoom = static_cast<float>(look.zoom);
        view.pan_x = static_cast<float>(look.pan_x);
        view.pan_y = static_cast<float>(look.pan_y);
        view.action = static_cast<uint8_t>(look.action);
        this->view_pub->publish(view);
    }

    void sendStats()
    {
        const bool has_begun =
            this->control.mode != ControlStateMsg::MODE_DISABLED;
        if (has_begun || this->run_time_s > 0.)
        {
            this->run_time_s += 1.;
        }

        station::RunTotals run;
        run.robot_mass_kg = this->robot.empty_mass_kg;
        run.energy_wh = this->control.energy_used_wh;

        run.bandwidth_mbps = this->run_time_s > 0.
                                 ? this->kbit_used / this->run_time_s / 1000.
                                 : 0.;

        run.dump_cycles = run.autonomous_dump_cycles =
            this->autonomy.cycles_done;
        const station::Points points = station::computePoints(run);

        RunStatsMsg msg;
        msg.header.stamp = this->now();
        msg.run_time_s = static_cast<float>(this->run_time_s);
        msg.energy_wh = static_cast<float>(run.energy_wh);
        msg.bandwidth_mbps = static_cast<float>(run.bandwidth_mbps);
        msg.berm_l = static_cast<float>(run.berm_l);
        msg.dump_cycles = static_cast<uint16_t>(run.dump_cycles);
        msg.points_mass = static_cast<float>(points.mass);
        msg.points_energy = static_cast<float>(points.energy);
        msg.points_bandwidth = static_cast<float>(points.bandwidth);
        msg.points_autonomy = static_cast<float>(points.autonomy);
        msg.points_total = static_cast<float>(points.total);
        this->stats_pub->publish(msg);
    }

protected:
    station::Controls controls{this->robot};
    station::Pad pad;
    double joy_heard_s{0.};
    uint32_t sequence{0};
    double run_time_s{0.};
    double kbit_used{0.};
    ControlStateMsg control;
    AutonomyStateMsg autonomy;

    rclcpp::Publisher<OperatorInputMsg>::SharedPtr input_pub;
    rclcpp::Publisher<ViewCommandMsg>::SharedPtr view_pub;
    rclcpp::Publisher<RunStatsMsg>::SharedPtr stats_pub;
    rclcpp::Subscription<JoyMsg>::SharedPtr joy_sub;
    rclcpp::Subscription<ControlStateMsg>::SharedPtr control_sub;
    rclcpp::Subscription<AutonomyStateMsg>::SharedPtr autonomy_sub;
    rclcpp::Subscription<LinkStatsMsg>::SharedPtr link_sub;
    rclcpp::TimerBase::SharedPtr input_timer;
    rclcpp::TimerBase::SharedPtr stats_timer;
};

}  // namespace lance

int main(int argc, char** argv)
{
    return lance::runNode<lance::OperatorNode>(argc, argv);
}
