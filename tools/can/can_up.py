#!/usr/bin/env python3
"""Makes CAN interfaces of the CANables that are plugged in. Linux only.

    pixi run can            once; asks for the password
    pixi run can --watch    and again, when one was unplugged

Which adapter gets which name: config/machines.yaml, by its serial number. On a
Mac the motors' container does this (src/motors/container).
"""
import subprocess
import sys
import time
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]


def plugged_in():
    """{serial number: /dev/ttyACM...} of everything that could be one."""
    found = {}

    for tty in Path('/sys/class/tty').glob('ttyACM*'):
        serial = (tty / 'device').resolve().parent / 'serial'
        if serial.exists():
            found[serial.read_text().strip()] = f'/dev/{tty.name}'

    return found

def is_up(interface):
    return Path(f'/sys/class/net/{interface}').exists()


def run(*command):
    subprocess.run(['sudo', *command], check=True)

def bring_up(device, interface):
    run('slcand', '-o', '-c', '-s8', device, interface)

    for _ in range(20):
        if is_up(interface):
            break

        time.sleep(0.1)

    link = ('ip', 'link', 'set', interface)
    run(*link, 'type', 'can', 'bitrate', '1000000')
    run(*link, 'up')
    run(*link, 'txqueuelen', '1000')
    print(f'{interface} is up, from {device}')


def bring_all_up(adapters):
    devices = plugged_in()
    missing = []

    for interface, serial in adapters.items():
        if is_up(interface):
            continue
        if serial in devices:
            bring_up(devices[serial], interface)
        else:
            missing.append(interface)

    return missing


def main():
    if sys.platform != 'linux':
        sys.exit("only on Linux: on a Mac the motors' container does this")

    machines = yaml.safe_load((ROOT / 'config/machines.yaml').read_text())
    adapters = machines['can_adapters']
    missing = bring_all_up(adapters)
    print(f'not plugged in: {", ".join(missing) or "none"}')

    while '--watch' in sys.argv:
        time.sleep(2)
        bring_all_up(adapters)


if __name__ == '__main__':
    try:
        main()
    except subprocess.CalledProcessError as error:
        sys.exit(f'{" ".join(error.cmd)}: failed')
