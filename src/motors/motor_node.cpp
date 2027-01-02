// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Takes /motors/commands, publishes /motors/states (20 Hz). Without a fresh
// command the motors stop, whatever happened to the rest of the program.

#include "common/log.hpp"
#include "common/profile.hpp"
#include "common/ros/convert.hpp"
#include "common/ros/node_base.hpp"
#include "motors/motor_bank.hpp"


namespace lance
{

struct MotorParams
{
    std::string source{"can"};
    std::string canbus{"canable_C"};
    double most_current_a{120.};

    void describe(ParamSet& set)
    {
        set.add(
            "source",
            this->source,
            "'can', or 'bench' for motors that turn freely");
        set.add("canbus", this->canbus, "Name of the CAN interface");
        set.add(
            "most_current_a",
            this->most_current_a,
            1.,
            120.,
            "No motor gets more than this, stator or supply. For a bench with a "
            "small power supply: 10");
    }
};

class MotorNode : public NodeBase
{
public:
    MotorNode() : NodeBase{"motors"}
    {
        ParamSet set;
        this->params.describe(set);
        this->loadParams(set);

        this->bank = this->params.source == "bench"
                         ? motors::makeBenchMotors(this->robot)
                         : motors::makePhoenixMotors(
                               this->robot,
                               this->params.canbus,
                               this->params.most_current_a);

        if (!this->bank)
        {
            this->setStatus(
                Health::Error,
                "built without Phoenix 6: no real motors here (src/motors/README.md)");
            return;
        }

        this->states_pub = this->create_publisher<MotorStatesMsg>(
            topics::MOTOR_STATES,
            topics::newest());
        this->commands_sub = this->create_subscription<MotorCommandsMsg>(
            topics::MOTOR_COMMANDS,
            topics::newest(),
            [this](const MotorCommandsMsg& msg)
            {
                this->bank->send(fromMsg(msg));
                this->valid_until_ns =
                    this->now().nanoseconds() + msg.valid_for_ms * 1'000'000LL;
            });
        this->timer = this->every(STEP_S, [this]() { this->step(); });
    }

protected:
    static constexpr double STEP_S = 0.05;

    void step()
    {
        PROFILE_SCOPE("motors/step");
        const int64_t now_ns = this->now().nanoseconds();
        if (now_ns > this->valid_until_ns)
        {
            this->bank->send({});
        }

        MotorStates states = this->bank->read(STEP_S);
        states.stamp_ns = now_ns;
        this->states_pub->publish(toMsg(states));

        const std::string problem = this->bank->problem();
        this->setStatus(problem.empty() ? Health::Ok : Health::Error, problem);
    }

protected:
    MotorParams params;
    std::unique_ptr<motors::MotorBank> bank;
    int64_t valid_until_ns{0};
    rclcpp::Publisher<MotorStatesMsg>::SharedPtr states_pub;
    rclcpp::Subscription<MotorCommandsMsg>::SharedPtr commands_sub;
    rclcpp::TimerBase::SharedPtr timer;
};

}  // namespace lance

int main(int argc, char** argv)
{
    return lance::runNode<lance::MotorNode>(argc, argv);
}
