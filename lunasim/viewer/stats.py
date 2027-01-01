"""The run's numbers for the live window: counted once per physics step, and
grouped into the rows its panel shows. Knows nothing of the window."""

import math
from dataclasses import dataclass

import numpy as np

from ..sim.hopper import BELT_DRIVE
from ..sim.mechanism import CHAIN_MAX, CHAIN_SPEED
from ..sim.power import ACTUATORS, AMBIENT, WARNING_C
from ..sim.stones import IN_HOPPER

LOAD_KG = 2.0  # least dug, and least unloaded, to count as a load
CALM, WARM, HOT = 'calm', 'warm', 'hot'  # how a row is coloured


@dataclass
class Row:
    label: str
    text: str
    fill: float = None  # 0 to 1 draws a bar
    tone: str = CALM


def clock(seconds):
    if not math.isfinite(seconds):
        return '--:--'
    seconds = max(0, int(math.ceil(seconds)))
    return f'{seconds // 60:02d}:{seconds % 60:02d}'


class RunStats:
    """Totals since the scene was loaded."""

    def __init__(self, a):
        self.pose = a.pose.copy()
        self.elapsed_s = self.distance_m = 0.0
        self.energy_wh = self.dig_s = 0.0
        self.peak_supply_a = 0.0
        self.hottest_c = AMBIENT
        self.stalls = self.cutoffs = 0
        self.was_stalled = self.was_tripped = False
        self.loads = 0
        self.load_start = float(a.rig.delivered)
        self.counted = False  # the load now aboard
        self.emptiest = 0.0  # kg left in the hopper since it was
        self.speed = 0.0

    def observe(self, a, dt):
        """Count the step the arena just took."""
        moved = float(np.hypot(*(a.pose[:2] - self.pose[:2])))
        self.pose = a.pose.copy()
        self.elapsed_s += dt
        self.distance_m += moved
        self.speed = moved / dt
        self.dig_s += dt if a.active_cut else 0.0
        self.energy_wh += a.power.voltage * a.power.supply_a * dt / 3600
        self.peak_supply_a = max(self.peak_supply_a, a.power.supply_a)
        self.hottest_c = max(self.hottest_c, *(m.temperature for m in a.power.motors))
        stalled, tripped = a.ladder.load.stalled, any(m.tripped for m in a.power.motors)
        self.stalls += stalled and not self.was_stalled
        self.cutoffs += tripped and not self.was_tripped
        self.was_stalled, self.was_tripped = stalled, tripped
        self.count_load(float(a.rig.delivered), float(a.hopper))

    def count_load(self, delivered, aboard):
        """A load is what was dug since the last one, however often the belt
        stops while it is unloaded."""
        if not self.counted:
            if delivered >= self.load_start + LOAD_KG:
                self.loads += 1
                self.counted, self.emptiest = True, aboard
            return
        self.emptiest = min(self.emptiest, aboard)
        if aboard > self.emptiest + LOAD_KG:
            self.counted, self.load_start = False, delivered


def heat_tone(motor):
    if motor.tripped or motor.temperature >= motor.cutout_c:
        return HOT
    return WARM if motor.temperature >= motor.cutout_c - WARNING_C else CALM


def motor_row(name, motor):
    """Temperature against the cutoff, with the current it draws."""
    fill = (motor.temperature - AMBIENT) / (motor.cutout_c - AMBIENT)
    amps = f'CUT OUT {motor.rest_s:.0f} s' if motor.tripped else f'{motor.current:.0f} A'
    text = f'{motor.temperature:.0f} °C   {amps}'
    return Row(name, text, min(1.0, max(0.0, fill)), heat_tone(motor))


def actuator_row(power):
    """The two linear actuators that lift the hopper: what each draws, and at what
    voltage they are driven, below zero on the way down."""
    return Row(
        'Lift actuators', f'{ACTUATORS} × {power.actuator_a:.1f} A   {power.actuator_v:+.1f} V'
    )


def drag_row(clogging):
    """What packed soil adds to the usual drag of each track."""
    left, right = clogging.share
    worst = max(left, right)
    tone = HOT if worst > 1 else WARM if worst > 0.4 else CALM
    return Row('Packed soil drag', f'left +{left:.0%}   right +{right:.0%}', tone=tone)


def battery_row(battery):
    tone = HOT if battery.charge < 0.1 else WARM if battery.charge < 0.25 else CALM
    return Row(
        'Battery', f'{battery.left:.0%}   {battery.open_v:.1f} V at rest', battery.left, tone
    )


def electronics_row(electronics):
    """The computer, the LiDAR and what else always runs."""
    if electronics.out:
        return Row('Electronics', 'OUT', tone=HOT)
    computer = electronics.computer_w
    return Row('Electronics', f'{electronics.watts:.0f} W, {computer:.0f} of it the computer')


def stones_row(stones):
    return Row('Stones', f'{stones.hits} hit, {(stones.where == IN_HOPPER).sum()} on board')


def scoops_row(ladder):
    """How many the stones knocked loose, and how many of those are gone."""
    hanging, gone = ladder.hanging.sum(), (ladder.torn & ~ladder.hanging).sum()
    return Row('Scoops', f'{hanging} loose, {gone} lost', tone=HOT)


def chain_row(a):
    ladder = a.ladder
    trouble = 'OFF ITS DRIVE' if ladder.off_drive else 'STALLED' if ladder.load.stalled else ''
    return Row('Chain', trouble or f'{chain_rps(a):+.0f} rev/s', tone=HOT if trouble else CALM)


def hopper_full(a):
    # Vibration can open a few millilitres between scoops.
    return round(a.rig.load_l, 1) >= round(a.rig.bin.capacity_l, 1)


def chain_rps(a):
    return a.rig.chain_speed * CHAIN_MAX / CHAIN_SPEED


def sections(a, run):
    """[(title, [Row])] for the panel, most used first."""
    pitch, roll = np.degrees(np.arctan(a.grade))
    rig, power, ladder = a.rig, a.power, a.ladder
    capacity = rig.bin.capacity_l
    result = [
        (
            'DRIVE',
            [
                Row('Speed', f'{math.copysign(run.speed, a.chassis.speed):+.2f} m/s'),
                Row('Heading', f'{np.degrees(a.pose[2]) % 360:.0f}°'),
                Row('Pitch / roll', f'{pitch:+.1f}° / {roll:+.1f}°'),
                Row(
                    'On the belly',
                    f'{getattr(a.chassis, "body_load", 0.0):.0f} N',
                    tone=WARM if getattr(a.chassis, 'body_load', 0.0) > 50 else CALM,
                ),
                Row('Driven', f'{run.distance_m:.1f} m'),
            ],
        ),
        (
            'HOPPER',
            [
                Row(
                    'Load',
                    f'{rig.load_l:.1f} / {capacity:.0f} L   {a.hopper:.1f} kg',
                    min(1.0, rig.load_l / capacity),
                    WARM if hopper_full(a) else CALM,
                ),
                Row('Lift', f'{rig.position:.0%}'),
                Row('Belt', f'{rig.belt_speed / BELT_DRIVE:+.0f} rev/s'),
                Row('Unloaded', f'{rig.delivered:.1f} kg in {run.loads}'),
                Row('Lost over the rear', f'{rig.rear_spill_kg:.1f} kg'),
            ],
        ),
        (
            'CUTTER',
            [
                Row('Depth', f'{1000 * a.cut_depth:.0f} mm'),
                chain_row(a),
                Row('Dug', f'{ladder.dug_kg:.1f} kg in {clock(run.dig_s)}'),
                *([stones_row(a.stones)] if a.stones else []),
                *([scoops_row(ladder)] if ladder.torn.any() else []),
            ],
        ),
        (
            'POWER',
            [
                Row('Supply', f'{power.voltage:.1f} V   {power.supply_a:.0f} A'),
                *([battery_row(power.battery)] if power.battery.drains else []),
                Row('Used', f'{run.energy_wh:.1f} Wh'),
                electronics_row(power.electronics),
                motor_row('Chain motor', power.chain),
                motor_row('Left track', power.left),
                motor_row('Right track', power.right),
                motor_row('Belt motor', power.belt),
                actuator_row(power),
                *([drag_row(power.clogging)] if power.clogging.looseness.any() else []),
            ],
        ),
    ]
    if a.match:
        score = a.match.report(a)
        area = 'Offload' if score['in_offload_zone'] else score['zone']
        result.insert(
            0,
            (
                'MATCH',
                [
                    Row('Zone', area),
                    Row('Berm', f'{score["scored_l"]:.1f} L'),
                    Row('Unloaded', f'{score["unloaded_l"]:.1f} L'),
                    Row('BCP, mass', f'{score["bcp_mass"]:.1f}'),
                    Row(
                        'Obstacle penalty',
                        f'{score["obstacle_penalty"]}',
                        tone=WARM if score['obstacle_penalty'] else CALM,
                    ),
                ],
            ),
        )
    return result


def summary(a, run):
    """[(label, text)] for the card at the end of a match."""
    score = a.match.report(a)
    lines = [
        ('Berm', f'{score["scored_l"]:.1f} L'),
        ('Unloaded', f'{score["unloaded_l"]:.1f} L in {run.loads} loads'),
        ('Dug', f'{a.ladder.dug_kg:.0f} kg in {clock(run.dig_s)}'),
        ('Lost over the rear', f'{a.rig.rear_spill_kg:.1f} kg'),
        ('Driven', f'{run.distance_m:.0f} m'),
        ('Motor energy', f'{run.energy_wh:.0f} Wh'),
        ('Hottest motor', f'{run.hottest_c:.0f} °C'),
        ('Stalls / cutoffs', f'{run.stalls} / {run.cutoffs}'),
        ('Construction points, mass', f'{score["bcp_mass"]:.1f}'),
        ('Obstacle penalty', f'{score["obstacle_penalty"]}'),
    ]
    return lines
