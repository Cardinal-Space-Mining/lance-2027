"""Makes the sound: motors as sums of harmonics that follow their speed, soil and
scraping as loops of random grains, and knocks as struck bodies ringing out.
Everything is computed when it starts, so there are no recordings to ship or
license. Knows only numpy, so that the player's process starts quickly."""

import numpy as np

RATE = 48000  # samples/s
BLOCK = 512  # samples made at a time, 11 ms
SMOOTH_S = 0.045  # how fast loudness and pitch follow the 20 Hz steps
LOOP_S = 5.0
MASTER = 1.0
SEED = 41

# name: (loudness, left -1 to right 1, [(times the motor's rev/s, strength)], gear noise).
# Shaft, poles and gear teeth. The two tracks differ slightly, as motors do.
MOTORS = {
    'track_left': (0.15, -0.35, [(1, 0.35), (2, 0.5), (4, 0.3), (7, 0.7), (14, 0.28),
                                 (21, 0.1)], 0.3),
    'track_right': (0.15, 0.35, [(1, 0.35), (2, 0.5), (4, 0.3), (7.05, 0.7), (14.1, 0.28),
                                 (21.1, 0.1)], 0.3),
    'chain': (0.17, 0.0, [(1, 0.5), (2, 0.5), (3, 0.3), (6, 0.6), (9, 0.35), (12, 0.25)], 0.5),
    'belt': (0.09, 0.0, [(1, 0.4), (2, 0.5), (5, 0.6), (10, 0.25)], 0.4),
    'lift': (0.10, 0.0, [(1, 0.4), (2, 0.5), (4, 0.5), (8.1, 0.4), (16.2, 0.2)], 0.4),
}  # fmt: skip
STALL_HZ = 97.0  # hum of a motor held still under current
# name: loudness of the loops made in loops().
LOOPS = {'soil': 0.34, 'dig': 0.5, 'pour': 0.36, 'patter': 0.22, 'wall_scrape': 0.3,
         'rock_scrape': 0.42, 'belly': 0.3, 'jam': 0.42}  # fmt: skip
# name: (loudness, left to right, knock struck each time round).
BEATS = {'shoes_left': (0.16, -0.35, 'shoe'), 'shoes_right': (0.16, 0.35, 'shoe'),
         'scoops': (0.13, 0.0, 'link')}  # fmt: skip
VARIANTS = 6  # of each knock, so that no two in a row are the same
MOST_KNOCKS = 40  # ringing at once
FASTEST_BEAT_HZ = 60.0


def sides(pan):
    """Loudness left and right for a place from -1 to 1, at constant power."""
    angle = (pan + 1) * np.pi / 4
    return np.array([np.cos(angle), np.sin(angle)]) * np.sqrt(2)


# --- Loops --------------------------------------------------------------------


def shaped_noise(rng, n, low_hz, high_hz, tilt=0.0):
    """Noise between two frequencies, falling off with frequency ** tilt. Made
    from its spectrum, so its end runs on into its start."""
    hz = np.fft.rfftfreq(n, 1 / RATE)
    size = (np.maximum(hz, 1) / 1000) ** -tilt
    size *= 1 / (1 + (low_hz / np.maximum(hz, 1)) ** 4) / (1 + (hz / high_hz) ** 4)
    noise = np.fft.irfft(size * np.exp(2j * np.pi * rng.random(len(hz))), n)
    return noise / noise.std()


def grains(rng, n, per_s, low_hz, high_hz, longest_s):
    """Many short bursts at random times, few of them loud: gravel."""
    count = int(per_s * n / RATE)
    envelope = np.zeros(n)
    loud = rng.pareto(2.2, count) + 0.15
    np.add.at(envelope, rng.integers(0, n, count), np.minimum(loud, 9.0))
    fade = np.exp(-np.arange(n) / (longest_s * RATE / 4))
    envelope = np.fft.irfft(np.fft.rfft(envelope) * np.fft.rfft(fade), n)
    sound = np.maximum(envelope, 0) * shaped_noise(rng, n, low_hz, high_hz)
    return sound / sound.std()


def swell(rng, n, hz, depth):
    """Slow uneven change of loudness, around 1."""
    return np.maximum(0.0, 1 + depth * shaped_noise(rng, n, 0.2, hz))


def loops(rng):
    n = int(LOOP_S * RATE)

    def gritty(per_s, low, high, longest_s, bed=0.0, change=0.25, change_hz=5.0):
        sound = grains(rng, n, per_s, low, high, longest_s)
        sound = sound + bed * shaped_noise(rng, n, low, high, 0.5)
        return sound * swell(rng, n, change_hz, change)

    def squeal(tones, change_hz):
        """Metal that sticks and slips: tones that come and go."""
        t = np.arange(n) / RATE
        parts = [
            np.sin(2 * np.pi * round(hz * LOOP_S) / LOOP_S * t + 0.6 * swell(rng, n, 9, 1.0))
            * np.maximum(0, shaped_noise(rng, n, 0.2, change_hz)) ** 2
            for hz in tones
        ]
        return sum(parts) / len(parts)

    made = {
        'soil': gritty(420, 180, 2600, 0.030, 0.35) + 0.6 * gritty(60, 90, 700, 0.07),
        'dig': gritty(260, 120, 3200, 0.045, 0.5, 0.35, 11) + 0.9 * gritty(45, 60, 420, 0.10),
        'pour': gritty(2600, 500, 6500, 0.012, 0.9, 0.15) + 0.3 * gritty(50, 120, 900, 0.05),
        'patter': gritty(150, 350, 4200, 0.012, 0.0, 0.3),
        'wall_scrape': gritty(500, 500, 5200, 0.02, 0.8, 0.35, 8)
        + 1.1 * squeal((830, 1270, 2140), 7),
        'rock_scrape': gritty(190, 130, 2400, 0.05, 0.8, 0.45, 12),
        'belly': gritty(240, 90, 1300, 0.05, 0.9, 0.3, 6),
        'jam': gritty(220, 300, 5200, 0.03, 0.6, 0.5, 16)
        + 1.6 * squeal((610, 1430, 1975, 2890), 14),
    }  # fmt: skip
    return {name: (sound / sound.std() / 4).astype(np.float32) for name, sound in made.items()}


# --- Knocks -------------------------------------------------------------------

# name: ([(Hz, strength, how long it rings in s)], (noise strength, low Hz, high Hz, s)).
# Low tones that die fast are weight, high ones that last are metal.
STRUCK = {
    # The wall's steel pipe, the frame behind it and the robot's own weight.
    'hit_wall': ([(62, 1.0, 0.10), (138, 0.8, 0.14), (311, 0.6, 0.28), (587, 0.42, 0.34),
                  (942, 0.26, 0.26), (1523, 0.14, 0.18)], (0.7, 80, 2400, 0.035)),
    'hit_structure': ([(48, 1.0, 0.13), (97, 0.8, 0.13), (214, 0.4, 0.12), (433, 0.2, 0.10)],
                      (0.7, 60, 1500, 0.05)),
    # Stone: a short dry clack over the thump, and grit.
    'hit_rock': ([(58, 1.0, 0.09), (121, 0.7, 0.07), (396, 0.4, 0.035), (1130, 0.4, 0.018),
                  (2270, 0.22, 0.011)], (0.9, 200, 4200, 0.045)),
    'jolt': ([(44, 1.0, 0.11), (83, 0.7, 0.10), (177, 0.3, 0.09), (505, 0.12, 0.10),
              (890, 0.06, 0.09)], (0.35, 60, 1400, 0.06)),
    'stop': ([(110, 0.8, 0.05), (260, 0.6, 0.06), (720, 0.3, 0.05)], (0.4, 200, 3000, 0.012)),
    'door': ([(190, 0.6, 0.05), (415, 0.7, 0.08), (930, 0.45, 0.07), (1710, 0.25, 0.05)],
             (0.5, 300, 5000, 0.012)),
    'stall': ([(52, 1.0, 0.13), (131, 0.8, 0.12), (287, 0.6, 0.15), (655, 0.4, 0.16),
               (1190, 0.25, 0.13)], (0.8, 100, 3500, 0.05)),
    'cutoff': ([(1450, 0.5, 0.012), (2600, 0.5, 0.010), (320, 0.6, 0.02)],
               (0.8, 800, 6000, 0.005)),
    # A stone under a scoop's teeth, then what may follow.
    'stone': ([(76, 0.7, 0.06), (420, 0.6, 0.05), (1310, 0.6, 0.05), (2480, 0.4, 0.035),
               (3750, 0.2, 0.02)], (0.8, 300, 6000, 0.025)),
    'caught': ([(66, 1.0, 0.12), (240, 0.8, 0.12), (690, 0.6, 0.16), (1420, 0.45, 0.16),
                (2210, 0.3, 0.12)], (1.0, 200, 5000, 0.11)),
    'torn': ([(85, 0.8, 0.10), (530, 0.8, 0.30), (1240, 0.7, 0.42), (1985, 0.55, 0.36),
              (3170, 0.4, 0.28), (4620, 0.2, 0.18)], (1.0, 400, 8000, 0.03)),
    'aboard': ([(105, 0.8, 0.06), (230, 0.7, 0.07), (560, 0.4, 0.05)], (0.5, 200, 2600, 0.02)),
    'thud': ([(70, 1.0, 0.05), (145, 0.6, 0.04)], (0.7, 100, 1200, 0.04)),
    # A track shoe coming down, and a scoop with its chain links.
    'shoe': ([(92, 0.8, 0.028), (340, 0.35, 0.022), (1240, 0.22, 0.016), (2310, 0.1, 0.012)],
             (0.8, 150, 2800, 0.020)),
    'link': ([(410, 0.3, 0.015), (1680, 0.5, 0.020), (2950, 0.4, 0.016), (4400, 0.2, 0.010)],
             (0.6, 700, 7000, 0.009)),
}  # fmt: skip
KNOCK_LOUDNESS = 0.85


def struck(rng, name):
    """One variant of a knock: its tones a little off and unevenly loud."""
    tones, (noise, low, high, noise_s) = STRUCK[name]
    longest = max(noise_s, *(ring for _, _, ring in tones))
    n = int(6 * longest * RATE)
    t = np.arange(n) / RATE
    off = rng.uniform(0.94, 1.06)
    sound = sum(
        strength * rng.uniform(0.6, 1.2) * np.exp(-t / ring)
        * np.sin(2 * np.pi * hz * off * rng.uniform(0.985, 1.015) * t)
        for hz, strength, ring in tones
    )  # fmt: skip
    hiss = shaped_noise(rng, n, low, high) * np.exp(-t / noise_s)
    sound = sound + 0.5 * noise * hiss
    sound[:48] *= np.linspace(0, 1, 48)  # 1 ms: no click before the knock
    sound[-480:] *= np.linspace(1, 0, 480)
    return (sound / abs(sound).max()).astype(np.float32)


# --- The mix ------------------------------------------------------------------


class Synth:
    """Give it what cues.Listener hears, and take blocks of stereo from it."""

    def __init__(self, seed=SEED):
        rng = self.rng = np.random.default_rng(seed)
        self.loops = loops(rng)
        self.gear = grains(rng, int(LOOP_S * RATE), 900, 700, 4200, 0.010).astype(np.float32)
        self.knocks = {name: [struck(rng, name) for _ in range(VARIANTS)] for name in STRUCK}
        names = [*MOTORS, *LOOPS, *BEATS]
        self.wanted = {name: (0.0, 0.0) for name in names}
        self.now = dict(self.wanted)
        # Turns a motor has made, and how far a beat is towards its next knock.
        self.at = {name: float(rng.random()) for name in names}
        self.first = {name: int(rng.integers(LOOP_S * RATE)) for name in names}  # loops' places
        self.played = 0  # samples
        self.ringing = []  # [samples, how far, left and right loudness]
        self.volume = self.volume_wanted = 1.0
        self.follow = 1 - np.exp(-BLOCK / RATE / SMOOTH_S)

    def hear(self, lasting, knocks=()):
        """Sounds that last go on until the next call; knocks start now."""
        self.wanted = {name: tuple(lasting.get(name, (0.0, 0.0))) for name in self.wanted}
        for name, loudness in knocks:
            self.strike(name, KNOCK_LOUDNESS * loudness, 0.0)

    def strike(self, name, loudness, pan, delay=0):
        if len(self.ringing) < MOST_KNOCKS:
            sound = self.knocks[name][self.rng.integers(VARIANTS)]
            self.ringing.append([sound, -delay, loudness * sides(pan)])

    def block(self):
        """The next BLOCK samples, left and right, within -1 to 1."""
        out = np.zeros((BLOCK, 2))
        for name in self.wanted:
            (loud, hz), (loud_wanted, hz_wanted) = self.now[name], self.wanted[name]
            if loud < 1e-4 and not loud_wanted:
                self.now[name] = 0.0, 0.0
                continue
            # Motors run up and down; a beat that fades keeps its pace.
            if not loud_wanted:
                hz_wanted = 0.4 * hz if name in MOTORS else hz
            elif loud < 1e-4:
                hz = 0.5 * hz_wanted if name in MOTORS else hz_wanted
            new = loud + self.follow * (loud_wanted - loud), hz + self.follow * (hz_wanted - hz)
            self.now[name] = new
            ramps = np.linspace(loud, new[0], BLOCK), np.linspace(hz, new[1], BLOCK)
            if name in MOTORS:
                self.motor(out, name, *ramps)
            elif name in LOOPS:
                out += (LOOPS[name] * ramps[0] * self.play(self.loops[name], name))[:, None]
            else:
                self.beat(name, *new)
        self.ring(out)
        self.played += BLOCK
        volume = np.linspace(self.volume, self.volume_wanted, BLOCK)
        self.volume = self.volume_wanted
        return np.tanh(MASTER * out) * volume[:, None]

    def play(self, loop, name):
        """The next stretch of a loop."""
        start = self.first[name] + self.played
        return np.take(loop, np.arange(start, start + BLOCK), mode='wrap')

    def motor(self, out, name, loud, hz):
        strength, pan, harmonics, gear = MOTORS[name]
        hum = np.clip(1 - hz / 4, 0, 1)  # held still, or nearly
        turns = self.at[name] + np.cumsum(hz + hum * STALL_HZ) / RATE
        # Every multiple used is a whole number of twentieths.
        self.at[name] = float(turns[-1] % 20)
        sound = sum(s * np.sin(2 * np.pi * times * turns) for times, s in harmonics)
        sound = sound + gear * np.clip(hz / 60, 0, 1.5) * self.play(self.gear, name)
        out += (strength * loud * sound)[:, None] * sides(pan)

    def beat(self, name, loud, hz):
        """Strike a knock each time a shoe or a scoop comes round."""
        strength, pan, knock = BEATS[name]
        step = min(hz, FASTEST_BEAT_HZ) * BLOCK / RATE
        before, after = self.at[name], self.at[name] + step
        if after >= 1:
            delay = int((1 - before) / step * BLOCK)
            uneven = self.rng.uniform(0.45, 1.0)
            self.strike(knock, strength * loud * uneven, pan, delay)
        self.at[name] = after % 1

    def ring(self, out):
        for knock in self.ringing:
            sound, at, loud = knock
            first, start = max(0, -at), max(0, at)
            piece = sound[start : start + BLOCK - first]
            out[first : first + len(piece)] += piece[:, None] * loud
            knock[1] = at + BLOCK
        self.ringing = [knock for knock in self.ringing if knock[1] < len(knock[0])]


def pcm(block):
    """A block as 16-bit little-endian samples, for the player or a WAV file."""
    return (block * 32767).astype('<i2').tobytes()
