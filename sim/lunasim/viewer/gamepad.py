"""Xbox controller driving, with LANCE's real teleop layout.

Reads the Linux joystick device (/dev/input/js*) directly, so it needs no
ROS, SDL or pygame. Axes are converted to the ROS `joy` convention the robot
code uses (stick up/left = +1, trigger released = +1, pressed = -1), and the
bindings follow lance/src/robot/core/hid_bindings.hpp and the drive mix in
teleop_controller.cpp:

  left stick         drive (Y forward, X turn), arcade mix l = f - o, r = f + o
  B / Y / X          low / medium / high speed (30 / 70 / 100 % of track max)
  right stick Y      raise / lower hopper
  right trigger      trencher speed (RB reverses)
  left trigger       hopper belt speed (LB reverses)
  A (hold)           disable: brake everything
  Back / Start       assisted mine / offload (press again to return)
  left stick click   pause / resume

Sim-only extras (unused by the robot while driving):
  D-pad left/right   orbit the camera      D-pad up / down   zoom
  right stick click  back to the chase camera

A controller can be plugged in or pulled out while the simulator runs.
"""

import array
import fcntl
import glob
import os
import struct
import threading
import time

from ..parameters import value
from ..sim.chassis import METRES_PER_MOTOR_REV
from ..sim.mechanism import BELT_MAX, CHAIN_MAX, Tools

# lance/config/actions/robot_control.json
TRACK_MAX_RPS = value('teleop', 'track_max_rps')
SPEEDS = {1: 0.3, 3: 0.7, 2: 1.0}  # button index -> scalar (B, Y, X)
DRIVE_DEADZONE = 0.1  # driving_magnitude_deadzone
STICK_DEADZONE = 0.05  # default_stick_deadzone
TRIGGER_ON = STICK_DEADZONE

# XboxControllerMappings
A, B, X, Y, LB, RB, BACK, START, GUIDE, LSTICK, RSTICK = range(11)
LX, LY, LT, RX, RY, RT, DPAD_X, DPAD_Y = range(8)

EVENT = struct.Struct('IhBB')  # time, value, type, number
BUTTON, AXIS, INIT = 0x01, 0x02, 0x80


def _ioctl_count(fd, request):
    n = array.array('B', [0])
    fcntl.ioctl(fd, request, n)
    return n[0]


class Gamepad:
    def __init__(self, path_glob='/dev/input/js*'):
        self.glob = path_glob
        self.name = None
        self.axes = [0.0] * 8
        self.buttons = [0] * 11
        self.was_active = False
        self.fill_combo = False
        self.scalar = SPEEDS[3]
        self.pressed = set()  # button presses not yet handled
        self.lock = threading.Lock()
        threading.Thread(target=self._run, daemon=True).start()

    @property
    def connected(self):
        return self.name is not None

    # -- device thread -------------------------------------------------------

    def _open(self):
        for path in sorted(glob.glob(self.glob)):
            try:
                fd = os.open(path, os.O_RDONLY)
            except OSError:
                continue
            try:
                # Skip mice and other fake joysticks: a gamepad has two sticks
                # and two triggers.
                if _ioctl_count(fd, 0x80016A11) >= 6 and _ioctl_count(fd, 0x80016A12) >= 8:
                    name = array.array('B', [0] * 128)
                    fcntl.ioctl(fd, 0x80006A13 + (0x10000 * len(name)), name)
                    return fd, name.tobytes().split(b'\0')[0].decode(errors='replace')
            except OSError:
                pass
            os.close(fd)
        return None, None

    def _reset(self):
        with self.lock:
            self.name = None
            self.axes = [0.0] * 8
            # Triggers rest at +1 in the ROS convention.
            self.axes[LT] = self.axes[RT] = 1.0
            self.buttons = [0] * 11
            self.pressed.clear()

    def _run(self):
        self._reset()
        while True:
            fd, name = self._open()
            if fd is None:
                time.sleep(2.0)
                continue
            self.name = name
            try:
                while True:
                    data = os.read(fd, EVENT.size)
                    if len(data) < EVENT.size:
                        break
                    _, value, kind, number = EVENT.unpack(data)
                    with self.lock:
                        if kind & AXIS and number < len(self.axes):
                            # ROS joy negates every SDL axis.
                            self.axes[number] = -value / 32767.0
                        elif kind & BUTTON and number < len(self.buttons):
                            if value and not self.buttons[number] and not kind & INIT:
                                self.pressed.add(number)
                            self.buttons[number] = value
            except OSError:
                pass  # unplugged
            os.close(fd)
            self._reset()

    # -- reading -------------------------------------------------------------

    def trigger(self, i):
        return min(1.0, max(0.0, (1.0 - self.axes[i]) / 2.0))

    def take(self, button):
        """True once per press."""
        with self.lock:
            if button in self.pressed:
                self.pressed.discard(button)
                return True
        return False

    def touched(self):
        """Any drive, dig or dump input away from rest."""
        if not self.connected:
            return False
        f, o = self.axes[LY], self.axes[LX]
        return (
            f * f + o * o >= DRIVE_DEADZONE**2
            or abs(self.axes[RY]) > STICK_DEADZONE
            or self.trigger(RT) > TRIGGER_ON
            or self.trigger(LT) > TRIGGER_ON
        )

    def adjustments(self):
        def stick(axis):
            return self.axes[axis] if abs(self.axes[axis]) >= STICK_DEADZONE else 0.0

        return stick(LY), stick(RY), self.trigger(RT), self.trigger(LT)

    def sample(self, chassis):
        """Belt speeds (m/s), independent tool commands, like ManualInput.sample."""
        for button, scalar in SPEEDS.items():
            if self.take(button):
                self.scalar = scalar
        f, o = self.axes[LY], self.axes[LX]

        def speed(axis, reverse, maximum):
            return self.trigger(axis) * maximum * (-1 if self.buttons[reverse] else 1)

        stroke = self.axes[RY]
        tools = Tools(
            stroke if abs(stroke) > STICK_DEADZONE else 0.0,
            speed(RT, RB, CHAIN_MAX),
            speed(LT, LB, BELT_MAX),
        )
        left = right = 0.0
        if self.buttons[A]:
            tools = Tools()
        elif f * f + o * o >= DRIVE_DEADZONE**2:
            left_mix, right_mix = f - o, f + o
            limit = self.scalar * TRACK_MAX_RPS
            s = limit / max(1.0, abs(left_mix), abs(right_mix)) * METRES_PER_MOTOR_REV
            left, right = left_mix * s, right_mix * s
        # Neutral brakes, as the keyboard does.
        if not left and not right:
            chassis.speed = chassis.turn = 0.0
        return left, right, tools, False

    def label(self):
        """Short status for the on-screen readout."""
        if not self.connected:
            return ''
        speed = {0.3: 'LOW', 0.7: 'MED', 1.0: 'HIGH'}[self.scalar]
        parts = ['PAD ' + speed]
        if self.trigger(RT) > TRIGGER_ON:
            parts.append('DIG')
        if self.trigger(LT) > TRIGGER_ON:
            parts.append('DUMP')
        if self.buttons[A]:
            parts.append('DISABLED')
        return '  ·  '.join(parts)


def label(pad):
    return '' if pad is None else pad.label()


def apply(sim, pad, dt):
    """Per-tick hook for the live window: pause, camera, and taking over driving."""
    if pad is None or not pad.connected:
        return
    assist = sim.controls.assist
    mine, dump = pad.take(BACK), pad.take(START)
    if pad.buttons[A]:
        assist.cancel()
    elif mine or dump:
        sim.controls.independent = True
        assist.toggle(mine, gamepad=True)
        sim.drive()
    touched = pad.touched()
    if pad.take(LSTICK):
        sim.pause()
    elif touched and not pad.was_active and (not sim.manual or sim.paused):
        sim.drive()
    pad.was_active = touched
    if pad.take(RSTICK):
        sim.chase_cam()
    # The unmodified D-pad belongs to the camera. Hold LB for the
    # controller's D-pad-right hopper constraint toggle.
    combo = bool(pad.buttons[LB] and pad.axes[DPAD_X] < -0.5)
    if combo and not pad.fill_combo:
        assist.limit_fill = not assist.limit_fill
        sim.dirty = True
    pad.fill_combo = combo
    turn = 0.0 if combo else pad.axes[DPAD_X]
    if abs(turn) > STICK_DEADZONE * 3:
        # Full deflection turns the view about 100 degrees a second.
        sim.turn_view(turn * 250 * dt)
    zoom = pad.axes[DPAD_Y]
    if abs(zoom) > 0.5:
        sim.zoom_view((1 - 1.2 * dt) if zoom > 0 else (1 + 1.2 * dt), smooth=False)
