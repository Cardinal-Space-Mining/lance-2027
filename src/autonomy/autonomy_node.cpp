// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Decides what the robot does by itself, in autonomy and in the assists. It
// only ever asks: control decides whether the robot obeys.
//
// Any program that publishes /autonomy/state can take this node's place, also
// one in Python: `pixi run launch replace:=autonomy=prototypes/my-idea/node.py`.

#include <lance_msgs/msg/autonomy_state.hpp>
#include <lance_msgs/msg/control_state.hpp>
#include <lance_msgs/msg/operator_input.hpp>

#include "autonomy/mission.hpp"
#include "autonomy/tasks.hpp"
#include "common/profile.hpp"
#include "common/ros/convert.hpp"
#include "common/ros/node_base.hpp"


namespace lance
{

using AutonomyStateMsg = lance_msgs::msg::AutonomyState;
using ControlStateMsg = lance_msgs::msg::ControlState;
using OperatorInputMsg = lance_msgs::msg::OperatorInput;

using autonomy::TaskKind;

class AutonomyNode : public NodeBase
{
public:
    AutonomyNode() :
        NodeBase{"autonomy"},
        mission{
            params,
            [this](TaskKind kind, double time_limit_s)
            {
                return autonomy::makeTask(
                    kind,
                    time_limit_s,
                    this->robot,
                    this->task_params);
            }}
    {
        ParamSet set;
        this->params.describe(set);
        this->task_params.describe(set);
        this->loadParams(set);

        this->state_pub = this->create_publisher<AutonomyStateMsg>(
            topics::AUTONOMY_STATE,
            topics::newest());
        this->pose_sub = this->create_subscription<PoseEstimateMsg>(
            topics::PERCEPTION_POSE,
            topics::newest(),
            [this](const PoseEstimateMsg& msg)
            { this->now_is.pose = fromMsg(msg); });
        this->terrain_sub = this->create_subscription<TerrainGridMsg>(
            topics::PERCEPTION_TERRAIN,
            topics::newest(),
            [this](const TerrainGridMsg& msg)
            {
                this->now_is.terrain =
                    std::make_shared<perception::TerrainGrid>(fromMsg(msg));
            });
        this->motors_sub = this->create_subscription<MotorStatesMsg>(
            topics::MOTOR_STATES,
            topics::newest(),
            [this](const MotorStatesMsg& msg)
            { this->now_is.motors = fromMsg(msg); });
        this->control_sub = this->create_subscription<ControlStateMsg>(
            topics::CONTROL_STATE,
            topics::newest(),
            [this](const ControlStateMsg& msg)
            {
                this->mode = msg.mode;
                this->now_is.hopper_load_kg = msg.hopper_load_kg;
                this->now_is.is_trencher_stalled = msg.is_trencher_stalled;
            });
        this->operator_sub = this->create_subscription<OperatorInputMsg>(
            topics::OPERATOR_INPUT,
            topics::newest(),
            [this](const OperatorInputMsg& msg) { this->assist = msg.assist; });
        this->timer = this->every(0.05, [this]() { this->step(); });
    }

protected:
    void step()
    {
        PROFILE_SCOPE("autonomy/step");
        this->now_is.time_s = this->now().seconds();
        this->followMode();

        const autonomy::Step step = this->mission.step(this->now_is);

        AutonomyStateMsg msg;
        msg.header.stamp = this->now();
        msg.header.frame_id = "odom";
        msg.task = static_cast<uint8_t>(this->mission.currentTask());
        msg.stage = step.stage;
        msg.reason = step.reason;
        msg.task_time_s =
            static_cast<float>(this->mission.taskTimeS(this->now_is));
        msg.task_time_limit_s = static_cast<float>(this->mission.taskLimitS());
        msg.cycles_done = static_cast<uint16_t>(this->mission.numCycles());
        msg.recoveries = static_cast<uint16_t>(this->mission.numRecoveries());
        msg.command = toMsg(step.command);

        for (const Pose2& pose : step.path)
        {
            msg.path.push_back(toMsg(pose));
        }

        this->state_pub->publish(msg);
    }

    /* Starts and ends the mission or an assist when the operator does. */
    void followMode()
    {
        constexpr TaskKind ASSIST_TASKS[] = {
            TaskKind::Idle,
            TaskKind::DriveToDig,
            TaskKind::Dig,
            TaskKind::Dump};

        const uint8_t wanted_assist =
            this->mode == ControlStateMsg::MODE_TELEOP ? this->assist : 0;
        if (this->mode == this->last_mode && wanted_assist == this->last_assist)
        {
            return;
        }

        this->last_mode = this->mode;
        this->last_assist = wanted_assist;

        this->mission.cancel();

        if (this->mode == ControlStateMsg::MODE_AUTONOMY)
        {
            this->mission.start(this->now_is);
        }
        else if (wanted_assist > 0 && wanted_assist < 4)
        {
            this->mission.startOnly(ASSIST_TASKS[wanted_assist], this->now_is);
        }
    }

protected:
    autonomy::MissionParams params;
    autonomy::TaskParams task_params;
    autonomy::Mission mission;
    autonomy::Situation now_is{.robot = this->robot, .arena = this->arena};

    uint8_t mode{ControlStateMsg::MODE_DISABLED};
    uint8_t assist{0};
    uint8_t last_mode{ControlStateMsg::MODE_DISABLED};
    uint8_t last_assist{0};

    rclcpp::Publisher<AutonomyStateMsg>::SharedPtr state_pub;
    rclcpp::Subscription<PoseEstimateMsg>::SharedPtr pose_sub;
    rclcpp::Subscription<TerrainGridMsg>::SharedPtr terrain_sub;
    rclcpp::Subscription<MotorStatesMsg>::SharedPtr motors_sub;
    rclcpp::Subscription<ControlStateMsg>::SharedPtr control_sub;
    rclcpp::Subscription<OperatorInputMsg>::SharedPtr operator_sub;
    rclcpp::TimerBase::SharedPtr timer;
};

}  // namespace lance

int main(int argc, char** argv)
{
    return lance::runNode<lance::AutonomyNode>(argc, argv);
}
