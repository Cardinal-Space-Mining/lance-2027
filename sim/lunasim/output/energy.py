"""Power checks for fixed plans and closed-loop controllers at 20 Hz."""


class PowerLog:
    def __init__(self, power):
        self.power = power
        self.start = self.percent()
        self.min_v = power.voltage
        self.peak_a = self.wh = 0.0
        self.peaks = [m.temperature for m in power.motors]
        self.trip_ticks = [0] * len(self.peaks)

    def percent(self):
        pack = self.power.battery
        return float(100 * pack.left) if pack.drains else None

    def tick(self):
        p = self.power
        self.min_v = min(self.min_v, p.voltage)
        self.peak_a = max(self.peak_a, p.supply_a)
        self.wh += p.voltage * p.supply_a / (20 * 3600)
        for i, motor in enumerate(p.motors):
            self.peaks[i] = max(self.peaks[i], motor.temperature)
            self.trip_ticks[i] += int(motor.tripped)

    def result(self):
        return dict(
            start_percent=self.start,
            end_percent=self.percent(),
            flat=bool(self.power.battery.flat),
            dead=self.power.out,
            energy_wh=float(self.wh),
            minimum_v=float(self.min_v),
            peak_supply_a=float(self.peak_a),
            thermal_cutoff=self.power.thermal_cutoff,
            motors={
                name: dict(peak_c=float(peak), tripped_s=ticks / 20)
                for name, peak, ticks in zip(
                    ('left', 'right', 'chain', 'belt'), self.peaks, self.trip_ticks, strict=True
                )
            },
        )
