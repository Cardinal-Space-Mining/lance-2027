// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Kraken X44 and X60 on their Talon FX, and the hopper's actuator on a Talon
// FXS, over CAN. Only compiled where Phoenix 6 is installed.
//
// A motor runs only after its controller was read back and has our limits, and
// if it was gone in between, only after everything was commanded off once: a
// cable that is plugged in again must not start anything.

#include <ctre/phoenix/cci/Diagnostics_CCI.h>
#include <net/if.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <ctre/phoenix6/TalonFX.hpp>
#include <ctre/phoenix6/TalonFXS.hpp>
#include <ctre/phoenix6/unmanaged/Unmanaged.hpp>
#include <format>
#include <mutex>
#include <thread>
#include <vector>

#include "common/log.hpp"
#include "motors/motor_bank.hpp"


namespace lance::motors
{

namespace
{

namespace phoenix = ctre::phoenix6;
namespace configs = ctre::phoenix6::configs;
namespace controls = ctre::phoenix6::controls;

using namespace std::chrono_literals;
using namespace units::literals;
using Hertz = units::frequency::hertz_t;
using Seconds = units::time::second_t;
using Signal = phoenix::BaseStatusSignal;
using TalonFX = phoenix::hardware::TalonFX;
using TalonFXS = phoenix::hardware::TalonFXS;
using Talon = phoenix::hardware::traits::CommonTalon;

constexpr const char* NAME = "motors";

// The controllers stop by themselves if this isn't renewed: whatever happens to
// this program or the computer, the motors are off after it.
constexpr int ENABLE_MS = 150;

// The CANable fell silent when commands came every 10 ms (bench, 29 December
// 2026), and never at these rates.
constexpr Hertz COMMAND_RATE{50.};
constexpr Hertz SPEED_RATE{50.};
constexpr Hertz STATE_RATE{20.};
constexpr Hertz WAKING_RATE{4.};
constexpr auto PAUSE_BETWEEN_REQUESTS = 150ms;

constexpr Seconds REPLY_TIMEOUT{0.25};
constexpr Seconds LONGEST_SILENCE{0.25};
constexpr int NUM_ATTEMPTS = 3;

// The robots' speed control, the same for all motors since 2026
constexpr double P_V_PER_RPS = 0.4;
constexpr double I_V_PER_TURN = 0.05;
constexpr double D_V_PER_RPSS = 0.0001;
constexpr double DEADBAND_SHARE = 0.05;

// Without a number Phoenix stops at 16 V, and a track at 80:1 needs 18.4
constexpr double MOST_V = 25.;
constexpr double ACTUATOR_MOST_V = 16.;
constexpr double ACTUATOR_SENSOR_V = 3.;  // at the upper end


/* What a controller has to have before its motor may turn. */
template<typename Config>
Config wantedConfig(const MotorSetup& setup)
{
    using namespace phoenix::signals;
    const double most_v = setup.is_brushed ? ACTUATOR_MOST_V : MOST_V;

    Config config;
    config.Slot0.kP = P_V_PER_RPS;
    config.Slot0.kI = I_V_PER_TURN;
    config.Slot0.kD = D_V_PER_RPSS;
    config.Slot0.kV = setup.feedforward_v_per_rps;
    config.MotorOutput.DutyCycleNeutralDeadband = DEADBAND_SHARE;
    config.MotorOutput.NeutralMode = NeutralModeValue::Coast;
    config.MotorOutput.Inverted =
        setup.is_inverted ? InvertedValue::Clockwise_Positive
                          : InvertedValue::CounterClockwise_Positive;
    config.CurrentLimits.StatorCurrentLimit =
        units::current::ampere_t{setup.stator_limit_a};
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit =
        units::current::ampere_t{setup.stator_limit_a};
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    // Otherwise it goes down to 40 A by itself after a second
    config.CurrentLimits.SupplyCurrentLowerTime = 0_s;
    config.Voltage.PeakForwardVoltage = units::voltage::volt_t{most_v};
    config.Voltage.PeakReverseVoltage = units::voltage::volt_t{-most_v};

    if constexpr (std::is_same_v<Config, configs::TalonFXSConfiguration>)
    {
        config.Commutation.MotorArrangement = MotorArrangementValue::Brushed_DC;
        config.ExternalTemp.TempSensorRequired =
            TempSensorRequiredValue::Not_Required;
    }

    return config;
}

template<typename Config>
bool isSame(const Config& a, const Config& b)
{
    // They keep fewer digits than they are sent
    const auto isNear = [](auto x, auto y)
    {
        return std::abs(static_cast<double>(x) - static_cast<double>(y)) <
               1e-3 + 1e-3 * std::abs(static_cast<double>(y));
    };

    bool is_same =
        isNear(a.Slot0.kP, b.Slot0.kP) && isNear(a.Slot0.kI, b.Slot0.kI) &&
        isNear(a.Slot0.kD, b.Slot0.kD) && isNear(a.Slot0.kV, b.Slot0.kV) &&
        isNear(
            a.MotorOutput.DutyCycleNeutralDeadband,
            b.MotorOutput.DutyCycleNeutralDeadband) &&
        a.MotorOutput.NeutralMode == b.MotorOutput.NeutralMode &&
        a.MotorOutput.Inverted == b.MotorOutput.Inverted &&
        isNear(
            a.CurrentLimits.StatorCurrentLimit,
            b.CurrentLimits.StatorCurrentLimit) &&
        a.CurrentLimits.StatorCurrentLimitEnable ==
            b.CurrentLimits.StatorCurrentLimitEnable &&
        isNear(
            a.CurrentLimits.SupplyCurrentLimit,
            b.CurrentLimits.SupplyCurrentLimit) &&
        a.CurrentLimits.SupplyCurrentLimitEnable ==
            b.CurrentLimits.SupplyCurrentLimitEnable &&
        isNear(
            a.CurrentLimits.SupplyCurrentLowerTime,
            b.CurrentLimits.SupplyCurrentLowerTime) &&
        isNear(a.Voltage.PeakForwardVoltage, b.Voltage.PeakForwardVoltage) &&
        isNear(a.Voltage.PeakReverseVoltage, b.Voltage.PeakReverseVoltage);

    if constexpr (std::is_same_v<Config, configs::TalonFXSConfiguration>)
    {
        is_same =
            is_same &&
            a.Commutation.MotorArrangement == b.Commutation.MotorArrangement &&
            a.ExternalTemp.TempSensorRequired ==
                b.ExternalTemp.TempSensorRequired;
    }

    return is_same;
}

/* Returns "", or why the controller can't be relied on. Writing makes a motor
 * twitch, so only what differs is written. */
template<typename Config, typename Controller>
std::string configure(Controller& controller, const MotorSetup& setup)
{
    const Config wanted = wantedConfig<Config>(setup);
    std::string problem;

    for (int attempt = 0; attempt < NUM_ATTEMPTS; attempt++)
    {
        Config found;
        const auto read =
            controller.GetConfigurator().Refresh(found, REPLY_TIMEOUT);
        if (read.IsOK() && isSame(found, wanted))
        {
            return "";
        }

        std::this_thread::sleep_for(PAUSE_BETWEEN_REQUESTS);
        const auto written =
            read.IsOK()
                ? controller.GetConfigurator().Apply(wanted, REPLY_TIMEOUT)
                : read;
        problem = written.IsOK() ? "it keeps other settings than it is given"
                                 : written.GetDescription();
        std::this_thread::sleep_for(PAUSE_BETWEEN_REQUESTS);
    }

    return problem;
}


/* One motor and its controller. Everything but setUp() is for one thread. */
class PhoenixMotor
{
public:
    PhoenixMotor(
        const MotorSetup& setup,
        std::string_view name,
        const phoenix::CANBus& bus) :
        name{name},
        setup{setup}
    {
        if (setup.is_brushed)
        {
            this->actuator = std::make_unique<TalonFXS>(setup.can_id, bus);
            this->place_v = &this->actuator->GetAnalogVoltage(false);
        }
        else
        {
            this->motor = std::make_unique<TalonFX>(setup.can_id, bus);
        }

        Talon& talon = this->talon();
        this->turns = &talon.GetPosition(false);
        this->speed = &talon.GetVelocity(false);
        this->supply_v = &talon.GetSupplyVoltage(false);
        this->supply_a = &talon.GetSupplyCurrent(false);
        this->stator_a = &talon.GetStatorCurrent(false);
        this->temperature = &talon.GetDeviceTemp(false);

#define FAULT(name, bit)                                                    \
    {                                                                       \
        &talon.GetFault_##name(false), &talon.GetStickyFault_##name(false), \
            static_cast<uint16_t>(bit)                                      \
    }
        this->faults = {
            FAULT(Hardware, FAULT_HARDWARE),
            FAULT(DeviceTemp, FAULT_TOO_HOT),
            FAULT(ProcTemp, FAULT_TOO_HOT),
            FAULT(Undervoltage, FAULT_UNDERVOLTAGE),
            FAULT(BridgeBrownout, FAULT_UNDERVOLTAGE),
            FAULT(StatorCurrLimit, FAULT_STATOR_LIMIT),
            FAULT(SupplyCurrLimit, FAULT_SUPPLY_LIMIT),
            FAULT(BootDuringEnable, FAULT_REBOOTED)};
#undef FAULT
    }

public:
    /* On the setup thread, for up to two seconds. */
    void setUp()
    {
        const std::string problem =
            this->motor
                ? this->prepare<configs::TalonFXConfiguration>(*this->motor)
                : this->prepare<configs::TalonFXSConfiguration>(
                      *this->actuator);

        if (problem.empty())
        {
            LOG_INFO(NAME, "{} is ready", this->name);
            this->is_set_up = true;
        }
        else
        {
            LOG_WARN_EVERY(5., NAME, "{}: {}", this->name, problem);
        }
    }

    bool needsSetup() const { return this->is_heard && !this->is_set_up; }
    bool isReady() const { return this->is_heard && this->is_set_up; }

    void addSignals(std::vector<Signal*>& all)
    {
        all.insert(
            all.end(),
            {this->turns,
             this->speed,
             this->supply_v,
             this->supply_a,
             this->stator_a,
             this->temperature});

        if (this->place_v)
        {
            all.push_back(this->place_v);
        }
        for (const Fault& fault : this->faults)
        {
            all.push_back(fault.now);
            all.push_back(fault.since_setup);
        }
    }

    /* Everything was commanded off: from here on it may run again. */
    void allow() { this->is_allowed = this->isReady(); }

    /* True if the motor was told to turn. */
    bool send(const MotorCommand& command)
    {
        if (!this->is_heard)
        {
            // Controllers keep quiet on a bus where nobody talks to them
            this->talon().SetControl(
                controls::NeutralOut{}.WithUpdateFreqHz(WAKING_RATE));
        }
        if (!this->isReady())
        {
            return false;
        }

        const bool is_on = this->is_allowed && command.mode != MotorMode::Off &&
                           std::isfinite(command.value);

        if (!is_on)
        {
            this->talon().SetControl(controls::NeutralOut{});
        }
        else if (command.mode == MotorMode::Velocity && this->motor)
        {
            using Speed = units::angular_velocity::turns_per_second_t;
            this->talon().SetControl(
                controls::VelocityVoltage{Speed{command.value}}
                    .WithEnableFOC(false)  // takes a licence that we don't have
                    .WithUpdateFreqHz(COMMAND_RATE));
        }
        else
        {
            const double volts =
                command.mode == MotorMode::Voltage
                    ? command.value
                    : command.value * this->setup.feedforward_v_per_rps;
            this->talon().SetControl(
                controls::VoltageOut{units::voltage::volt_t{volts}}
                    .WithEnableFOC(false)
                    .WithUpdateFreqHz(COMMAND_RATE));
        }

        return is_on;
    }

    /* After the signals were refreshed. */
    MotorState read()
    {
        const bool was_ready = this->isReady();
        this->is_heard =
            this->speed->GetTimestamp().IsValid() &&
            this->speed->GetTimestamp().GetLatency() < LONGEST_SILENCE;

        if (was_ready && !this->is_heard)
        {
            LOG_WARN(NAME, "{} is gone", this->name);
            this->talon().SetControl(controls::NeutralOut{});
            this->is_allowed = false;
        }
        if (!this->is_heard)
        {
            this->is_set_up = false;  // it may come back as another one
        }

        MotorState state;
        state.is_connected = this->is_heard;
        state.position_turns =
            this->place_v
                ? this->place_v->GetValueAsDouble() / ACTUATOR_SENSOR_V
                : this->turns->GetValueAsDouble();

        if (this->is_heard)
        {
            state.velocity_rps = this->speed->GetValueAsDouble();
            state.supply_current_a = this->supply_a->GetValueAsDouble();
            state.stator_current_a = this->stator_a->GetValueAsDouble();
            state.temperature_c = this->temperature->GetValueAsDouble();

            for (const Fault& fault : this->faults)
            {
                state.faults |= fault.now->GetValue() ? fault.bit : 0;
                state.past_faults |=
                    fault.since_setup->GetValue() ? fault.bit : 0;
            }
        }

        return state;
    }

    double supplyVoltage() const
    {
        return this->is_heard ? this->supply_v->GetValueAsDouble() : 0.;
    }

public:
    const std::string_view name;

protected:
    struct Fault
    {
        phoenix::StatusSignal<bool>* now;
        phoenix::StatusSignal<bool>* since_setup;
        uint16_t bit;
    };

protected:
    Talon& talon()
    {
        return this->motor ? static_cast<Talon&>(*this->motor)
                           : static_cast<Talon&>(*this->actuator);
    }

    template<typename Config, typename Controller>
    std::string prepare(Controller& controller)
    {
        std::vector<Signal*> signals;
        this->addSignals(signals);
        Signal::SetUpdateFrequencyForAll(STATE_RATE, signals);
        this->speed->SetUpdateFrequency(SPEED_RATE);
        controller.OptimizeBusUtilization();  // the rest 4 times a second

        const std::string problem = configure<Config>(controller, this->setup);
        if (problem.empty())
        {
            controller.ClearStickyFaults();
        }

        return problem;
    }

protected:
    const MotorSetup setup;
    std::unique_ptr<TalonFX> motor;  // one of these two
    std::unique_ptr<TalonFXS> actuator;

    phoenix::StatusSignal<units::angle::turn_t>* turns;
    phoenix::StatusSignal<units::angular_velocity::turns_per_second_t>* speed;
    phoenix::StatusSignal<units::voltage::volt_t>* supply_v;
    phoenix::StatusSignal<units::current::ampere_t>* supply_a;
    phoenix::StatusSignal<units::current::ampere_t>* stator_a;
    phoenix::StatusSignal<units::temperature::celsius_t>* temperature;
    phoenix::StatusSignal<units::voltage::volt_t>* place_v{nullptr};
    std::vector<Fault> faults;

    std::atomic<bool> is_heard{false};
    // Set by the setup thread, taken back by the other one. In between only the
    // setup thread talks to the controller
    std::atomic<bool> is_set_up{false};
    bool is_allowed{false};
};


class PhoenixMotors : public MotorBank
{
public:
    PhoenixMotors(
        const RobotModel& robot,
        const std::string& canbus,
        double most_current_a) :
        canbus{canbus},
        bus{canbus}
    {
        c_Phoenix_Diagnostics_SetSecondsToStart(-1);  // no server for its app

        for (size_t i = 0; i < NUM_MOTORS; i++)
        {
            MotorSetup setup = robot.motors[i];
            setup.stator_limit_a =
                std::min(setup.stator_limit_a, most_current_a);
            this->motors[i] = std::make_unique<PhoenixMotor>(
                setup,
                MOTOR_NAMES[i],
                this->bus);
            this->motors[i]->addSignals(this->signals);
        }

        this->setup_thread = std::thread{[this]() { this->setUpMotors(); }};
    }

    ~PhoenixMotors() override
    {
        {
            const std::lock_guard lock{this->mutex};
            this->is_running = false;
        }

        this->stopping.notify_all();
        this->setup_thread.join();
        this->send({});
    }

public:
    void send(const MotorCommands& commands) override
    {
        bool is_all_off = true;

        for (const MotorCommand& command : commands)
        {
            is_all_off = is_all_off && command.mode == MotorMode::Off;
        }

        bool is_any_on = false;

        for (size_t i = 0; i < NUM_MOTORS; i++)
        {
            if (is_all_off)
            {
                this->motors[i]->allow();
            }

            is_any_on = this->motors[i]->send(commands[i]) || is_any_on;
        }

        if (is_any_on)
        {
            ctre::phoenix::unmanaged::FeedEnable(ENABLE_MS);
        }
    }

    MotorStates read(double /* step_s */) override
    {
        Signal::RefreshAll(false, this->signals);

        MotorStates states;

        for (size_t i = 0; i < NUM_MOTORS; i++)
        {
            states.motors[i] = this->motors[i]->read();
            states.bus_voltage_v = std::max(
                states.bus_voltage_v,
                this->motors[i]->supplyVoltage());
        }

        return states;
    }

    std::string problem() const override
    {
        if (::if_nametoindex(this->canbus.c_str()) == 0)
        {
            return std::format(
                "there is no CAN interface {}: plug the adapter in, then "
                "`pixi run can`",
                this->canbus);
        }

        std::string missing;

        for (const auto& motor : this->motors)
        {
            if (!motor->isReady())
            {
                missing +=
                    (missing.empty() ? "" : ", ") + std::string{motor->name};
            }
        }

        return missing.empty() ? "" : "not ready on CAN: " + missing;
    }

protected:
    void setUpMotors()
    {
        std::unique_lock lock{this->mutex};

        while (this->is_running)
        {
            lock.unlock();

            for (const auto& motor : this->motors)
            {
                if (motor->needsSetup() && this->is_running)
                {
                    motor->setUp();
                }
            }

            lock.lock();
            this->stopping.wait_for(
                lock,
                500ms,
                [this]() { return !this->is_running; });
        }
    }

protected:
    const std::string canbus;
    phoenix::CANBus bus;
    std::array<std::unique_ptr<PhoenixMotor>, NUM_MOTORS> motors;
    std::vector<Signal*> signals;

    std::mutex mutex;
    std::condition_variable stopping;
    std::atomic<bool> is_running{true};
    std::thread setup_thread;
};

}  // namespace


std::unique_ptr<MotorBank> makePhoenixMotors(
    const RobotModel& robot,
    const std::string& canbus,
    double most_current_a)
{
    return std::make_unique<PhoenixMotors>(robot, canbus, most_current_a);
}

}  // namespace lance::motors
