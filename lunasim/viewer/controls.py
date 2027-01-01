"""Manual command sampling at the physics tick boundary."""

import ctypes
import ctypes.util

from ..parameters import value
from ..sim.chassis import METRES_PER_MOTOR_REV
from ..sim.mechanism import BELT_MAX, CHAIN_MAX, Tools
from .assist import Assist

KEYBOARD_SPEED = value('teleop', 'keyboard_speed_m_per_s')
KEYBOARD_TURN = value('teleop', 'keyboard_turn_m_per_s')
KEYBOARD_MINING_RPS = value('teleop', 'keyboard_mining_rps')
MINING_DEPTH_M = value('teleop', 'mining_depth_m')

TOOL_KEYS = frozenset('zxcbnm')
DRIVE_KEYS = TOOL_KEYS | frozenset(('w', 'a', 's', 'd', 'up', 'down', 'left', 'right', 'q', 'e'))
MOTION_KEYS = frozenset('ijkluo')
CONTINUOUS_KEYS = DRIVE_KEYS | MOTION_KEYS


class KeyProbe:
    """Ask the X server which keys are physically down right now.

    Tk only learns that a key went up from a KeyRelease event. Under XWayland
    a release can go missing while the window is busy rendering, and then the
    simulator believes the key is held forever: LANCE keeps driving, and
    pressing the key again does nothing because it already looks held. Asking
    the server directly each tick makes a lost release harmless.
    """

    def __init__(self):
        self.x = self.display = None
        self.codes = {}
        try:
            x = ctypes.CDLL(ctypes.util.find_library('X11') or 'libX11.so.6')
            x.XOpenDisplay.argtypes = [ctypes.c_char_p]
            x.XOpenDisplay.restype = ctypes.c_void_p
            x.XStringToKeysym.argtypes = [ctypes.c_char_p]
            x.XStringToKeysym.restype = ctypes.c_ulong
            x.XKeysymToKeycode.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
            x.XKeysymToKeycode.restype = ctypes.c_ubyte
            x.XQueryKeymap.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
            display = x.XOpenDisplay(None)
        except (OSError, AttributeError):
            return
        if display:
            self.x, self.display = x, display

    def code(self, key):
        """X keycode for one of our lowercase key names, or 0 if unknown."""
        if key not in self.codes:
            code = 0
            for name in (key, key.capitalize(), '_'.join(p.capitalize() for p in key.split('_'))):
                sym = self.x.XStringToKeysym(name.encode())
                if sym:
                    code = self.x.XKeysymToKeycode(self.display, sym)
                    if code:
                        break
            self.codes[key] = code
        return self.codes[key]

    def down(self, keys, fallback):
        """Sample both edges in one query. Keep Tk state for unmapped keys."""
        if self.display is None:
            return keys & fallback
        state = ctypes.create_string_buffer(32)
        if not self.x.XQueryKeymap(self.display, state):
            return keys & fallback
        bits = state.raw
        pressed = set()
        for key in keys:
            code = self.code(key)
            if code:
                if bits[code >> 3] & (1 << (code & 7)):
                    pressed.add(key)
            elif key in fallback:
                pressed.add(key)
        return pressed


class ManualInput:
    def __init__(self):
        self.assist = Assist()
        self.held = set()
        self.independent = False
        self.chain = self.belt = 10

    def clear(self):
        self.held.clear()
        self.assist.cancel()

    def press(self, key):
        self.held.add(key)
        if key in ('5', '6'):
            self.chain = max(0, min(10, self.chain + (1 if key == '6' else -1)))
        if key in ('7', '8'):
            self.belt = max(0, min(10, self.belt + (1 if key == '8' else -1)))

    def release(self, key):
        self.held.discard(key)

    def sync(self, probe, driving=True):
        """Read current controls without replaying earlier presses or repeats."""
        keys = CONTINUOUS_KEYS if driving else MOTION_KEYS
        current = probe.down(keys, self.held)
        self.held.difference_update(keys)
        self.held.update(current)

    def adjustments(self):
        keys = self.held
        return (
            bool(keys & {'w', 'up'}) - bool(keys & {'s', 'down'}),
            ('x' in keys) - ('z' in keys),
            self.chain / 10 if 'c' in keys else 0.0,
            self.belt / 10 if 'n' in keys else 0.0,
        )

    def sample(self, chassis):
        k = self.held
        forward = bool(k & {'w', 'up'}) - bool(k & {'s', 'down'})
        steer = bool(k & {'a', 'left'}) - bool(k & {'d', 'right'})
        v = forward * (KEYBOARD_MINING_RPS * METRES_PER_MOTOR_REV if 'e' in k else KEYBOARD_SPEED)
        turn = steer * KEYBOARD_TURN
        # Manual neutral engages the drive brake. Automated belt plans keep
        # the normal acceleration and coasting model.
        if not v or v * chassis.speed < 0:
            chassis.speed = 0.0
        if not turn or turn * chassis.turn < 0:
            chassis.turn = 0.0
        if k & TOOL_KEYS:
            self.independent = True
        elif k & {'q', 'e'}:
            self.independent = False
        if self.independent:
            tools = Tools(
                ('x' in k) - ('z' in k),
                (('c' in k) - ('b' in k)) * CHAIN_MAX * self.chain / 10,
                (('n' in k) - ('m' in k)) * BELT_MAX * self.belt / 10,
            )
            return v - turn, v + turn, tools, False
        return v - turn, v + turn, MINING_DEPTH_M if 'e' in k else 0, 'q' in k
