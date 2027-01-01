"""Empirical LANCE-2 motor feedback for velocity commands at the KSC replay rate."""

import math
from dataclasses import dataclass

from ..parameters import PARAMETERS


@dataclass(frozen=True)
class Feedback:
    """Position in motor revolutions, or normalized stroke for the actuator."""

    position: float = 0.0
    velocity: float = 0.0
    current_a: float = 0.0


class MotorBank:
    """One independent bank per robot. No wall clock or measured speeds as inputs."""

    def __init__(self, configuration: str, actuator_position: float):
        if configuration not in ('r1', 'r2') or 'motors' not in PARAMETERS:
            raise ValueError('KSC motor calibration requires LANCE-2 and r1 or r2')
        if not 0 <= actuator_position <= 1:
            raise ValueError('Actuator position outside normalized stroke')
        group = PARAMETERS['motors']
        self.limits = group[configuration + '_limits_a']['value']
        self.track = group[configuration + '_track']['value']
        self.stroke = group[configuration + '_stroke']['value']
        self.tools = group['tools']['value']
        self.acceleration = group['acceleration_per_amp']['value']
        self.state = [Feedback(), Feedback(), Feedback(actuator_position), Feedback(), Feedback()]

    def step(self, commands, dt: float, *, disabled=(False,) * 5, extra_load_a=(0.0,) * 5):
        """Advance left, right, actuator, trencher and conveyor in that order.

        Commands are turns/s except the signed normalized actuator drive.
        extra_load_a is additional opposing load in equivalent stator amps.
        """
        if (
            not math.isfinite(dt)
            or dt <= 0
            or any(len(row) != 5 for row in (commands, disabled, extra_load_a))
        ):
            raise ValueError('Expected positive time step and five channels')
        if not all(math.isfinite(u) for u in commands) or not all(
            math.isfinite(a) and a >= 0 for a in extra_load_a
        ):
            raise ValueError('Invalid command or load')
        turn = abs(commands[0] - commands[1])
        result = []
        for i, (old, u, limit, load) in enumerate(
            zip(self.state, commands, self.limits, extra_load_a)
        ):
            if disabled[i] or not u:
                result.append(Feedback(old.position))
                continue
            if i == 2:
                down, up, amps = self.stroke
                current = amps + load
                speed = 0 if current >= limit else (up if u > 0 else down) * max(-1, min(u, 1))
                position = max(0.0, min(1.0, old.position + speed * dt))
                result.append(
                    Feedback(position, (position - old.position) / dt, min(limit, current))
                )
                continue
            if i < 2:
                bias, slope, steering, loss, turn_loss = self.track
                demand = bias + slope * abs(u) + steering * turn + load
                deficit = loss + turn_loss * turn
            else:
                amps, offset, gain = self.tools[i - 3]
                demand = amps + load
                deficit = offset + gain * abs(u)
            target = math.copysign(max(0.0, abs(u) - deficit), u)
            # Reserve steady load first. A sustained overload stalls this shaft.
            if demand >= limit:
                result.append(Feedback(old.position, 0.0, limit))
                continue
            response = self.acceleration[i] * dt
            change = (limit - demand) * response
            dv = max(-change, min(target - old.velocity, change))
            speed = old.velocity + dv
            result.append(
                Feedback(old.position + speed * dt, speed, min(limit, demand + abs(dv) / response))
            )
        self.state = result
        return tuple(result)
