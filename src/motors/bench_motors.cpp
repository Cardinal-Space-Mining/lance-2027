// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "motors/motor_bank.hpp"

#include <algorithm>
#include <cmath>


namespace lance::motors
{

namespace
{

constexpr double REACTION_TIME_S = 0.1;

class BenchMotors : public MotorBank
{
public:
    explicit BenchMotors(const RobotModel& robot) : robot{robot}
    {
        this->states.motors[HOPPER_ACTUATOR].position_turns = 0.5;
    }

public:
    void send(const MotorCommands& commands) override
    {
        this->commands = commands;
    }

    MotorStates read(double step_s) override
    {
        const double share = 1. - std::exp(-step_s / REACTION_TIME_S);
        this->states.bus_voltage_v = 25.;

        for (size_t i = 0; i < NUM_MOTORS; i++)
        {
            MotorState& state = this->states.motors[i];
            const double limit_rps = this->robot.motors[i].max_rps;
            const double wanted_rps =
                this->commands[i].mode == MotorMode::Velocity
                    ? std::clamp(this->commands[i].value, -limit_rps, limit_rps)
                    : 0.;

            state.is_connected = true;
            state.velocity_rps += (wanted_rps - state.velocity_rps) * share;
            state.position_turns += state.velocity_rps * step_s;
            state.supply_current_a = std::abs(state.velocity_rps) * 0.05;
            state.stator_current_a = std::abs(state.velocity_rps) * 0.1;
            state.temperature_c = 25.;
        }

        double& lift = this->states.motors[HOPPER_ACTUATOR].position_turns;
        lift = std::clamp(lift, 0., 1.);
        return this->states;
    }

protected:
    const RobotModel& robot;
    MotorCommands commands{};
    MotorStates states;
};

}  // namespace


std::unique_ptr<MotorBank> makeBenchMotors(const RobotModel& robot)
{
    return std::make_unique<BenchMotors>(robot);
}

}  // namespace lance::motors
