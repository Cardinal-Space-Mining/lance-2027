"""The robot's motor controllers as phoenix_ros_driver presents them.

On the robot, phoenix-driver (`src/lance2/phx6_driver.cpp`) stands between
lance's TalonCtrl commands and the Talon FX and FXS controllers, and reports
each motor's status and faults. This model takes the same commands and gives
the same reports from LunaSIM's own motors (sim/power.py), so lance sees real
loads: a buried chain draws current, a pushing track sits at its current limit
with the fault set, and a hot one cuts out for six seconds.

No ROS imports here, so the model is tested without a ROS install.
"""

import math
from dataclasses import dataclass

from ..parameters import value
from ..sim.chassis import METRES_PER_MOTOR_REV
from ..sim.mechanism import Tools
from ..sim.power import AMBIENT, BELT, CHAIN, TRACK, actuator_rate

TRACK_LEFT, TRACK_RIGHT, TRENCHER, HOPPER_BELT, HOPPER_ACT = MOTORS = (
    'track_left',
    'track_right',
    'trencher',
    'hopper_belt',
    'hopper_act',
)

# phoenix_ros_driver/msg/TalonCtrl.msg
PERCENT_OUTPUT, VELOCITY, VOLTAGE, DISABLED = 0, 2, 4, 15
# phoenix_ros_driver/msg/TalonInfo.msg, status
ENABLED, CONNECTED = 1, 2
# Phoenix 6 signals: ControlModeValue, MotorOutputStatusValue, BridgeOutputValue.
NEUTRAL_OUT = 1
CONTROL_MODES = {PERCENT_OUTPUT: 3, VOLTAGE: 11, VELOCITY: 13}
OUTPUT_OFF, MOTORING = 1, 3
BRIDGE_COAST, BRIDGE_TRAPEZOIDAL = 0, 6
# Bits of the fault field, as in the KSC 2026 recordings.
DEVICE_TEMP, STATOR_LIMIT = 1 << 2, 1 << 9

GAINS = value('talon', 'velocity_gains')
DEADBAND = value('talon', 'neutral_deadband')
ACTUATOR_VOLTS = value('talon', 'actuator_volts')
ACTUATOR_LIMIT_V = value('talon', 'voltage_limit_v')
TURNS_WRAP = value('talon', 'position_wrap_turns')
BOARD_AT_AMBIENT, BOARD_PER_DEGREE = value('talon', 'processor_temperature')


@dataclass
class Command:
    """The last TalonCtrl received."""

    mode: int = DISABLED
    value: float = 0.0


@dataclass
class Status:
    """A TalonInfo and a TalonFaults, less their headers."""

    position: float = 0.0  # turns of the motor; stroke, 0 to 1, for the actuators
    velocity: float = 0.0
    acceleration: float = 0.0
    device_temp: float = 0.0
    processor_temp: float = 0.0
    bus_voltage: float = 0.0
    supply_current: float = 0.0
    output_percent: float = 0.0
    output_voltage: float = 0.0
    output_current: float = 0.0
    motor_state: int = OUTPUT_OFF
    bridge_mode: int = BRIDGE_COAST
    control_mode: int = NEUTRAL_OUT
    status: int = 0
    faults: int = 0
    sticky_faults: int = 0


class SpeedControl:
    """One controller's output. It runs its loop a thousand times a second, so
    within a tick the motor settles where the loop's voltage balances it."""

    def __init__(self, kind):
        self.kP, self.kI, self.kV = GAINS[kind]
        self.integral_v = 0.0

    def target(self, command, motor, supply_v, dt):
        """The speed (turns/s) the command drives the motor to."""
        if command.mode == VELOCITY:
            return self.follow(command.value, motor, supply_v, dt)
        self.integral_v = 0.0
        if command.mode == PERCENT_OUTPUT:
            volts = command.value * supply_v
        elif command.mode == VOLTAGE:
            volts = command.value
        else:
            return 0.0
        if abs(volts) < DEADBAND * supply_v:
            return 0.0
        return settled(volts, motor.emf, motor)

    def follow(self, speed, motor, supply_v, dt):
        # Too small an output is taken as none: a slow command does nothing.
        if abs((self.kP + self.kV) * speed) < DEADBAND * supply_v:
            self.integral_v = 0.0
            return 0.0
        if not motor.limited:
            self.integral_v += self.kI * (speed - motor.velocity) * dt
        volts = (self.kV + self.kP) * speed + self.integral_v
        target = settled(volts, motor.emf + self.kP, motor)
        return target if target * speed > 0 else 0.0


def settled(volts, volts_per_speed, motor):
    drop = math.copysign(motor.resistance * motor.current, volts)
    return (volts - drop) / volts_per_speed if abs(volts) > abs(drop) else 0.0


class TalonBank:
    def __init__(self):
        self.commands = {name: Command() for name in MOTORS}
        self.enabled = False
        kinds = {TRACK_LEFT: TRACK, TRACK_RIGHT: TRACK, TRENCHER: CHAIN, HOPPER_BELT: BELT}
        self.controls = {name: SpeedControl(kind) for name, kind in kinds.items()}
        self.turns = dict.fromkeys(kinds, 0.0)
        self.velocity = dict.fromkeys(MOTORS, 0.0)
        self.sticky = dict.fromkeys(MOTORS, 0)

    def receive(self, name, mode, command_value):
        self.commands[name] = Command(int(mode), float(command_value))

    def active(self, name):
        """The command in force: none while the robot is disabled."""
        return self.commands[name] if self.enabled else Command()

    def prepare(self, arena, dt):
        """Arena.step's arguments for this tick: belts (m/s), tools, stroke."""
        power = arena.power
        motors = self.motors(power)
        targets = {
            name: control.target(self.active(name), motors[name], power.voltage, dt)
            for name, control in self.controls.items()
        }
        stroke = arena.rig.position + self.stroke_rate(power.voltage, arena.hopper) * dt
        return (
            targets[TRACK_LEFT] * METRES_PER_MOTOR_REV,
            targets[TRACK_RIGHT] * METRES_PER_MOTOR_REV,
            Tools(0, targets[TRENCHER], targets[HOPPER_BELT]),
            min(1.0, max(0.0, stroke)),
        )

    def stroke_rate(self, supply_v, hopper_kg):
        command = self.active(HOPPER_ACT)
        scale = {PERCENT_OUTPUT: supply_v, VOLTAGE: 1.0, VELOCITY: ACTUATOR_VOLTS}
        volts = command.value * scale.get(command.mode, 0.0)
        if abs(volts) < DEADBAND * supply_v:
            return 0.0
        limit = min(supply_v, ACTUATOR_LIMIT_V)
        return actuator_rate(min(limit, max(-limit, volts)), hopper_kg)

    @staticmethod
    def motors(power):
        return {
            TRACK_LEFT: power.left,
            TRACK_RIGHT: power.right,
            TRENCHER: power.chain,
            HOPPER_BELT: power.belt,
        }

    # --- Reports --------------------------------------------------------------

    def observe(self, arena, dt):
        """Each controller's Status after the tick."""
        power = arena.power
        reports = {
            name: self.motor_status(name, motor, dt) for name, motor in self.motors(power).items()
        }
        reports[HOPPER_ACT] = Status(
            position=arena.rig.position,
            device_temp=AMBIENT,
            processor_temp=board_temperature(AMBIENT),
            output_voltage=power.actuator_v,
            output_current=power.actuator_a,
        )
        for name, report in reports.items():
            self.complete(name, report, power.voltage)
        return reports

    def motor_status(self, name, motor, dt):
        self.turns[name] = wrapped(self.turns[name] + motor.velocity * dt)
        acceleration = (motor.velocity - self.velocity[name]) / dt
        self.velocity[name] = motor.velocity
        commanded = self.active(name).value != 0
        return Status(
            position=self.turns[name],
            velocity=motor.velocity,
            acceleration=acceleration,
            device_temp=motor.temperature,
            processor_temp=board_temperature(motor.temperature),
            output_voltage=motor.volts,
            output_current=motor.current,
            faults=fault_bits(motor, commanded),
        )

    def complete(self, name, report, supply_v):
        self.sticky[name] |= report.faults
        report.sticky_faults = self.sticky[name]
        report.bus_voltage = supply_v
        if supply_v <= 0:
            return  # without power it does not answer
        report.status = CONNECTED | ENABLED * self.enabled
        report.output_percent = report.output_voltage / supply_v
        report.supply_current = abs(report.output_percent) * report.output_current
        report.control_mode = CONTROL_MODES.get(self.active(name).mode, NEUTRAL_OUT)
        if report.output_current:
            report.motor_state, report.bridge_mode = MOTORING, BRIDGE_TRAPEZOIDAL


def fault_bits(motor, commanded):
    """The fault field, as a built-in int: ROS does not send numpy's."""
    # A hot motor's limit is nothing, so it is then at its limit too.
    at_limit = commanded and (motor.limited or motor.tripped)
    return DEVICE_TEMP * bool(motor.tripped) | STATOR_LIMIT * bool(at_limit)


def board_temperature(motor_c):
    return BOARD_AT_AMBIENT + BOARD_PER_DEGREE * (motor_c - AMBIENT)


def wrapped(turns):
    """A Talon counts turns from -TURNS_WRAP and starts over at TURNS_WRAP."""
    return (turns + TURNS_WRAP) % (2 * TURNS_WRAP) - TURNS_WRAP
