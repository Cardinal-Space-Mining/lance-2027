"""Starts what resolve.py works out. `pixi run launch role:=... robot:=...`"""
import json
import os
import sys
import time
from pathlib import Path

from launch import LaunchDescription
from launch.actions import ExecuteProcess, LogInfo
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'launch'))
import resolve  # noqa: E402


def start_command(entry, started):
    command = [part.replace('{time}', started) for part in entry['command']]
    return ExecuteProcess(
        cmd=command,
        name=entry['name'],
        cwd=str(ROOT),
        output='screen'
    )

def start_node(entry):
    # Two programs may run the same code: this one needs a name of its own
    has_double = entry['name'] == 'station_perception'
    name = entry['name'] if has_double else None

    # A crash costs a second, not the run: each starts from nothing
    is_ours = entry['package'] == 'lance'
    is_debugged = 'prefix' in entry

    return Node(
        package=entry['package'],
        executable=entry['program'],
        name=name,
        parameters=[entry['values']],
        remappings=list(entry['topics'].items()),
        prefix=entry.get('prefix'),
        respawn=is_ours and not is_debugged,
        respawn_delay=1.0,
        output='screen'
    )


def write_plan(plan, started):
    """Beside the recording: what ran, with every value."""
    about = {'started': started, 'commit': resolve.version(), **plan}
    file = ROOT / f'recordings/{started}.launch.json'
    file.write_text(json.dumps(about, indent=2))


def generate_launch_description():
    plan = resolve.resolve(
        resolve.parse([word for word in sys.argv if ':=' in word]))
    resolve.claim_slot(plan['slot'])
    os.environ['ROS_DOMAIN_ID'] = str(plan['slot'])

    started = time.strftime('%Y-%m-%d_%H-%M-%S')
    (ROOT / 'recordings').mkdir(exist_ok=True)

    if any(entry['name'] == 'recorder' for entry in plan['programs']):
        write_plan(plan, started)

    choices = [f'{name}:={value}' for name, value in plan['choices'].items()]
    actions = [LogInfo(msg=' '.join(choices))]

    for entry in plan['programs']:
        if 'command' in entry:
            actions.append(start_command(entry, started))
        else:
            actions.append(start_node(entry))

    return LaunchDescription(actions)
