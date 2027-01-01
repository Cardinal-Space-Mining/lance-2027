"""Supply and motors of the robot: the two tracks, the bucket ladder, the
hopper's belt and its two linear actuators.
"""

import math

from ..parameters import value
from .battery import STEADY, Battery
from .chassis import METRES_PER_MOTOR_REV
from .clogging import CLEAN, Clogging
from .electronics import Electronics
from .excavation import DEADZONE, IDLE, KT, TRACK_EFFICIENCY, TRACK_KT

# Per motor: a track, the chain, the belt.
TRACK, CHAIN, BELT = range(3)
RESISTANCE = value('power', 'resistance_ohm')
EMF = value('power', 'back_emf')
CAPACITIES = value('power', 'heat_capacity')
EXCHANGE = value('power', 'heat_exchange')
CURRENT_HEAT = value('power', 'current_heat')
TURNING_HEAT = value('power', 'turning_heat')
GEAR_HEAT = value('power', 'gear_heat')
COOLING = value('power', 'cooling')
CUTOUT = value('power', 'cutout_c')

TRACK_LIMIT = value('power', 'track_limit_a')
BELT_LIMIT = value('power', 'belt_limit_a')
TRACK_ACCEL, CHAIN_ACCEL = value('power', 'acceleration')
BIAS, SPEED, TURN = value('power', 'track_drag')
AMBIENT = value('power', 'ambient_c')
CUTOUT_REST, CUTOUT_AMPS, CUTOUT_GAIN = value('power', 'cutout')
WARNING_C = 10  # below the cutout, for the displays
NEAR_LIMIT = 0.98  # of a current limit counts as at it
BELT_LOAD, BELT_LOAD_PER_KG, BELT_START = value('power', 'belt_load_a')
LIFT_LOAD, LIFT_LOAD_PER_KG, LOWER_LOAD = value('power', 'actuator_load')
STROKE_PER_VOLT, STROKE_PER_AMP = value('power', 'actuator_speed')
ACTUATORS = 2
DUTY = value('power', 'bite_duty')
IMPULSE = value('power', 'bite_impulse')
SETTLED_V = 0.1  # the supply's voltage is found, to within this


class Shaft:
    """One motor. Its controller holds the current at a limit, at which it
    still pushes, and cuts it to nothing for a few seconds when the motor is
    both hot and working hard.

    Its winding, where the controller's sensor sits, and the rest of its mass
    each have a temperature. Hard work shows within seconds in the winding,
    while the rest takes minutes to follow and to cool."""

    def __init__(self, kind=TRACK):
        self.velocity = self.current = self.acceleration_a = 0.0
        self.temperature = AMBIENT
        self.tripped = False
        self.protected = True  # a hot motor cuts out
        self.limited = False  # by the controller, below what was asked of it
        self.rest_s = self.strain = 0.0
        self.resistance, self.emf = RESISTANCE[kind], EMF[kind]
        self.winding_capacity, self.body_capacity = CAPACITIES[kind]
        self.exchange = EXCHANGE[kind]
        self.per_amp, self.per_square_amp = CURRENT_HEAT[kind]
        self.per_turn, self.per_square_turn, self.body_share = TURNING_HEAT[kind]
        self.gear_heat = GEAR_HEAT[kind]
        self.cooling_at_rest, self.cooling_per_turn = COOLING[kind]
        self.cutout_c = CUTOUT[kind]
        self.acceleration = CHAIN_ACCEL if kind == CHAIN else TRACK_ACCEL

    @property
    def temperature(self):
        """What the controller reports and acts on."""
        return self.winding_c

    @temperature.setter
    def temperature(self, celsius):
        """The whole motor: a hot winding in a cold motor would cool in seconds."""
        self.winding_c = self.body_c = celsius

    @property
    def volts(self):
        """What the controller puts across the motor."""
        return self.emf * self.velocity + math.copysign(
            self.resistance * self.current, self.velocity
        )

    def limit(self, nominal):
        if not self.protected:
            self.tripped, self.rest_s = False, 0.0
        return 0.0 if self.tripped else nominal

    def solve(self, target, load, amps, voltage, dt):
        if not target:
            return 0.0, 0.0, 0.0
        limit = min(amps, voltage / self.resistance)
        if load >= limit:
            return 0.0, limit, 0.0
        # No regeneration. Braking is ideal, acceleration uses the remaining
        # stator current. Solve V = Ke n + R (Iload + delta_n / response).
        old = max(0.0, math.copysign(1, target) * self.velocity)
        response = dt * self.acceleration
        ceiling = (voltage - self.resistance * load) / self.emf
        if ceiling > old:
            ceiling = old + (ceiling - old) / (1 + self.resistance / (self.emf * response))
        speed = min(abs(target), ceiling, old + response * (limit - load))
        accel = max(0.0, speed - old) / response
        return math.copysign(speed, target), load + accel, accel

    def heat(self, amps, squared_amps, dt):
        """Warm up and cool down for a step, given the means of the current and of its square."""
        speed = abs(self.velocity)
        current = self.per_amp * amps + self.per_square_amp * squared_amps
        turning = max(0.0, self.per_turn * speed - self.per_square_turn * speed**2)
        to_body = self.body_share * turning
        to_winding = current + turning - to_body + self.gear_heat * speed
        passed_on = self.exchange * (self.winding_c - self.body_c)
        cooling = self.cooling_at_rest + self.cooling_per_turn * speed
        lost = cooling * (self.winding_c - AMBIENT)
        self.winding_c += (to_winding - passed_on - lost) * dt / self.winding_capacity
        self.body_c += (to_body + passed_on) * dt / self.body_capacity
        self.protect(squared_amps, dt)

    def protect(self, squared_amps, dt):
        """Cut out once the motor has been hot for long enough at this current
        (a second at CUTOUT_AMPS, much longer below it), then rest."""
        if self.tripped:
            self.rest_s -= dt
            self.tripped = self.rest_s > 1e-9
        elif self.protected and self.temperature >= self.cutout_c:
            self.strain += dt * math.exp(min(20.0, CUTOUT_GAIN * (squared_amps - CUTOUT_AMPS**2)))
            if self.strain >= 1:
                self.tripped, self.rest_s, self.strain = True, CUTOUT_REST, 0.0
        else:
            self.strain = 0.0


class Power:
    def __init__(self, seed=0, tracks=CLEAN, battery=STEADY):
        self.clogging = Clogging(seed, tracks)
        self.battery = Battery(battery)
        self.electronics = Electronics(seed)
        self.left, self.right, self.chain = Shaft(), Shaft(), Shaft(CHAIN)
        self.belt = Shaft(BELT)
        self.actuator_v = self.actuator_a = 0.0  # each of the two
        self.voltage = self.battery.open_v
        self.supply_a = 0.0
        self.chain_limit = 0.0
        self.mean_a = self.peak_a = 0.0

    @property
    def shafts(self):
        return self.left, self.right, self.chain

    @property
    def motors(self):
        """Every motor that heats up; the belt's turns at the speed it is told."""
        return *self.shafts, self.belt

    @property
    def out(self):
        """The robot is dead: its computer went out with the battery."""
        return self.electronics.out

    @property
    def belt_stuck(self):
        """The hopper's load holds the belt, with its motor at its limit."""
        return not self.belt.velocity and self.belt.current > 0

    @property
    def thermal_cutoff(self):
        """Whether hot motors lose current and cut out, as the robot's do.
        Off, they still heat up but nothing comes of it: a practice aid."""
        return all(shaft.protected for shaft in self.motors)

    @thermal_cutoff.setter
    def thermal_cutoff(self, on):
        for shaft in self.motors:
            shaft.protected = bool(on)

    def drive(self, left, right, chain, limit, forces, load, dt, feedback=False, weight=1.0):
        """Solve all three motors together. Previous contact supplies shaft loads.
        weight is the robot's with its load over its empty weight: the rollers
        and guides of the tracks carry it, and their friction grows with it."""
        shafts = self.shafts
        targets = left / METRES_PER_MOTOR_REV, right / METRES_PER_MOTOR_REV, chain
        turn = abs(targets[0] - targets[1])
        loads = [
            (BIAS + SPEED * abs(speed) + TURN * turn) * weight * (1 + packed)
            + force * METRES_PER_MOTOR_REV / (2 * math.pi * TRACK_KT * TRACK_EFFICIENCY)
            for speed, force, packed in zip(targets[:2], forces, self.clogging.share)
        ]
        # A jam retries the blocked scoop at the next step. Never feed the
        # jam torque back as an unconditional zero-speed command.
        loads.append(IDLE + (load.torque_nm / KT if chain > 0 and not load.stalled else 0))
        self.chain_limit = limit if feedback else self.chain.limit(limit)
        limits = self.left.limit(TRACK_LIMIT), self.right.limit(TRACK_LIMIT), self.chain_limit
        self.voltage, self.supply_a, state = self.share_supply(targets, loads, limits, dt)
        for shaft, target, cap, solution in zip(shafts, targets, limits, state):
            shaft.velocity, shaft.current, shaft.acceleration_a = solution
            shaft.limited = bool(target) and shaft.current >= NEAR_LIMIT * cap
            if feedback:
                shaft.velocity = target
                shaft.acceleration_a = 0.0
        for shaft in shafts[:2]:
            shaft.heat(shaft.current, shaft.current**2, dt)
        belts = [shaft.velocity * METRES_PER_MOTOR_REV for shaft in shafts[:2]]
        self.clogging.advance([speed * dt for speed in belts])
        return *belts, self.chain.velocity

    def share_supply(self, targets, loads, limits, dt):
        """The voltage at which the battery gives just what the motors and the rest take
        from it: that, the current, and each motor's speed and currents at it."""
        open_v, ohm, others = self.battery.open_v, self.battery.ohm, self.others_w

        def taken(voltage):
            state = [
                s.solve(u, f, cap, voltage, dt)
                for s, u, f, cap in zip(self.shafts, targets, loads, limits)
            ]
            # PWM supply current equals stator current times duty.
            supply = sum(
                i * min(1.0, (s.emf * abs(v) + s.resistance * i) / max(voltage, 1e-9))
                for s, (v, i, _) in zip(self.shafts, state)
            ) + others / max(voltage, 1.0)
            return supply, state

        voltage, enough, too_high = open_v, 0.0, open_v
        for _ in range(8):
            supply, state = taken(voltage)
            updated = open_v - ohm * supply
            if abs(updated - voltage) < 1e-5:
                break
            if updated > voltage:
                enough = max(enough, voltage)
            else:
                too_high = min(too_high, voltage)
            voltage = (voltage + max(0.0, updated)) / 2
        if abs(updated - voltage) < SETTLED_V:
            return voltage, supply, state
        # A nearly empty battery answers a little more current with a lot less voltage, and
        # those steps swing about the solution. Close in on it instead.
        for _ in range(14):
            voltage = (enough + too_high) / 2
            supply, state = taken(voltage)
            if open_v - ohm * supply > voltage:
                enough = voltage
            else:
                too_high = voltage
        return voltage, min(supply, open_v / ohm), state

    def finish(self, load, requested, dt):
        """Sample the engagement pulse, integrating copper loss over a pitch."""
        motor = self.chain
        if not requested:
            load.stalled = False
            mean = peak = sample = square = 0.0
        elif load.stalled or self.chain_limit <= IDLE or motor.velocity == 0:
            motor.velocity = 0.0
            load.stalled = True
            mean = peak = sample = min(self.chain_limit, self.voltage / motor.resistance)
            square = mean**2
        elif abs(motor.velocity) < DEADZONE:
            motor.velocity = 0.0
            mean = peak = sample = square = 0.0
        else:
            base = IDLE + motor.acceleration_a + load.lifting_a + load.stone_a
            cutting = load.bite_a if motor.velocity > 0 else 0.0
            mean = min(self.chain_limit, base + cutting)
            # Transfer any impulse clipped by the stator limit to the rest
            # of the pitch so the same mean work is delivered.
            peak = min(self.chain_limit, base + cutting * (1 - IMPULSE + IMPULSE / DUTY))
            low = (mean - DUTY * peak) / (1 - DUTY)
            sample = peak if load.phase < DUTY else low
            square = DUTY * peak**2 + (1 - DUTY) * low**2
        self.mean_a, self.peak_a = mean, peak
        load.current_a = motor.current = sample
        motor.limited = bool(requested) and peak >= NEAR_LIMIT * self.chain_limit
        motor.heat(mean, square, dt)
        # Correct the predicted supply after this tick's contact. The
        # winding loss uses RMS current, shaft work uses the mean.
        watts = motor.emf * abs(motor.velocity) * mean + motor.resistance * square
        for track in (self.left, self.right):
            watts += abs(track.volts) * track.current
        watts += self.others_w
        open_v = self.battery.open_v
        ohm = self.battery.ohm
        self.voltage = (open_v + math.sqrt(max(0.0, open_v**2 - 4 * ohm * watts))) / 2
        # No battery gives more than its resistance lets through, however much is asked.
        self.supply_a = min(watts / self.voltage, open_v / (2 * ohm)) if self.voltage > 0 else 0.0
        self.battery.draw(self.supply_a, dt)
        self.electronics.advance(self.voltage, dt)

    @property
    def others_w(self):
        """What the belt, the actuators and the electronics take."""
        actuators = ACTUATORS * abs(self.actuator_v) * self.actuator_a
        return abs(self.belt.volts) * self.belt.current + actuators + self.electronics.watts

    def within_voltage(self, stroke_rate, hopper_kg):
        """A speed asked of the actuators, as far as the supply's voltage drives them."""
        if not stroke_rate:
            return 0.0
        fastest = abs(actuator_rate(math.copysign(self.voltage, stroke_rate), hopper_kg))
        return max(-fastest, min(fastest, stroke_rate))

    def run_hopper(self, belt_rps, stroke_rate, hopper_kg, dt):
        """The belt's motor as near to the speed asked of it as current and voltage allow,
        and the actuators at the speed the rig moves them. The belt drags the load over
        the hopper's floor, and sticks when starting that takes more than the limit."""
        belt = self.belt
        limit = belt.limit(BELT_LIMIT)
        load = belt_amps(hopper_kg) * (1 if belt.velocity else BELT_START)
        belt.velocity, belt.current, _ = belt.solve(belt_rps, load, limit, self.voltage, dt)
        belt.limited = bool(belt_rps) and belt.current >= NEAR_LIMIT * limit
        belt.heat(belt.current, belt.current**2, dt)
        self.actuator_a = actuator_amps(stroke_rate, hopper_kg)
        self.actuator_v = actuator_volts(stroke_rate, self.actuator_a)


def belt_amps(hopper_kg):
    """Current that keeps the hopper's belt turning under a load."""
    return BELT_LOAD + BELT_LOAD_PER_KG * hopper_kg


def actuator_amps(stroke_rate, hopper_kg):
    """Current of each actuator. The hopper's own weight lowers it."""
    if stroke_rate > 0:
        return LIFT_LOAD + LIFT_LOAD_PER_KG * hopper_kg
    return LOWER_LOAD if stroke_rate < 0 else 0.0


def actuator_volts(stroke_rate, amps):
    """The voltage at which the actuators move at a speed (stroke/s) under
    the load that takes amps; actuator_rate is the inverse."""
    if not stroke_rate:
        return 0.0
    return (stroke_rate + math.copysign(STROKE_PER_AMP * amps, stroke_rate)) / STROKE_PER_VOLT


def actuator_rate(volts, hopper_kg):
    if not volts:
        return 0.0
    rate = STROKE_PER_VOLT * abs(volts) - STROKE_PER_AMP * actuator_amps(volts, hopper_kg)
    return math.copysign(max(0.0, rate), volts)
