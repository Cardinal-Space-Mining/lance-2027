#!/usr/bin/env python3
"""Shows live which motors are on the CAN bus, and how much of them gets lost.

    tools/can/can_look.py [canable_C]

Nothing moves: it only listens, and sends an empty message now and then, as the
controllers keep quiet until somebody speaks. Good for finding a loose wire:
watch it and move the wires one by one. Linux only.
"""
import collections
import socket
import statistics
import struct
import sys
import time

# 16 bytes: number, length, data. A long number has the top bit set
FRAME = struct.Struct('=IB3x8s')
IS_LONG = 0x80000000
TALON = 0x0204  # what kind of device, by which maker


def listen(bus, seconds):
    """{motor: {kind of message: [when]}}"""
    heard = collections.defaultdict(lambda: collections.defaultdict(list))
    until = time.monotonic() + seconds

    while (now := time.monotonic()) < until:
        bus.settimeout(until - now)

        try:
            number, _, _ = FRAME.unpack(bus.recv(FRAME.size))
        except TimeoutError:
            break

        if number & IS_LONG and (number & 0x1FFFFFFF) >> 16 == TALON:
            heard[number & 63][number].append(time.monotonic())

    return heard

def count_missing(kinds):
    """Regular messages come evenly, so a gap tells how many are missing."""
    missing = 0

    for times in kinds.values():
        gaps = [b - a for a, b in zip(times, times[1:])]
        if len(gaps) < 8:
            continue

        usual = statistics.median(gaps)
        missing += sum(max(0, round(gap / usual) - 1) for gap in gaps)

    return missing


def main():
    interface = sys.argv[1] if len(sys.argv) > 1 else 'canable_C'
    bus = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    bus.bind((interface,))

    while True:
        bus.send(FRAME.pack(0x123, 0, b''))
        heard = listen(bus, 1.0)
        motors = []

        for motor, kinds in sorted(heard.items()):
            num_messages = sum(len(times) for times in kinds.values())
            share = count_missing(kinds) / num_messages
            motors.append(
                f'ID {motor}: {num_messages:3} messages, {share:4.0%} lost')

        print(time.strftime('%H:%M:%S '), '   |   '.join(motors) or 'silence')


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except OSError as error:
        sys.exit(f'{error}: first tools/can/can_up.py')
