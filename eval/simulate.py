"""Runs autonomous missions in LunaSIM, each in an arena of its own, without a
screen and as fast as the computer can, and says how they went.

    pixi run simulate                       seeds 1 to 6, two minutes each
    pixi run simulate 7 8 9 --minutes 15    these, a whole match
    pixi run simulate 7 set:=simulator.start='1.0 1.0 3.93' with:=careful

Words with := go to the launch. What is judged is the simulator's truth, points
are by src/station/score. The same seed gives the same run. Each leaves a folder
in recordings/simulated/: truth.json, mission.json, and the launch's log.

Seeds from 312 on stay closed until a program is finished (README.md).
"""
import argparse
import json
import os
import queue
import re
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RUNS = ROOT / 'recordings/simulated'
CLOSED_FROM = 312

ROBOT_KG = 61.
RADIO_MBPS = 0.74  # the budget of src/link/channels.hpp: nothing measures it here
OUT_OF_TIME = 'out of time'  # as src/autonomy/mission.cpp says it
WALL_S_PER_S = 3.  # slower than this, and something hangs
STARTING_S = 60.
# What a node warns of: [lidar_node-1] [WARN] [1798915463.700] [lidar]: no weights
WARNING = re.compile(r'\[(?:WARN|ERROR|FATAL)\] \[[\d.]+\] \[(.+?)\]: (.*)')

WORDS = [
    'source:=sim',
    'without:=controller,bridge,dashboard,foxglove,recorder',
    'replace:=operator=eval/simulated_driver.py'
]
TITLES = [
    'seed', 'got to', 'there after s', 'dug kg', 'berm L', 'cycles', 'rocks hit',
    'craters', 'out of time', 'driven m', 'stood still s', 'Wh', 'points']


def parse_arguments():
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('words', nargs='*', help='seeds, and launch words')
    parser.add_argument('--minutes', type=float, default=2.)
    parser.add_argument(
        '--jobs', type=int, default=2, help='how many at once, 3 cores each')
    return parser.parse_intermixed_args()

def sort_words(words):
    """(seeds, words for the launch, values of its set:=)"""
    seeds, others, values = [], [], []

    for word in words:
        if word.isdigit():
            seeds.append(int(word))
        elif word.startswith('set:='):
            values.append(word.removeprefix('set:='))
        elif ':=' in word:
            others.append(word)
        else:
            sys.exit(f'{word}: neither a seed nor a word:=value')

    if any(seed >= CLOSED_FROM for seed in seeds):
        sys.exit(f'Seeds from {CLOSED_FROM} on stay closed: eval/README.md')

    return seeds or list(range(1, 7)), others, values


def run(seed, folder, slot, options, others, values):
    """One mission. Returns what it left, or why there is nothing."""
    seconds = options.minutes * 60
    settings = {
        'seed': seed,
        'duration': seconds,
        'rate': 0,
        'cpu': 'yes',  # a graphics card rounds differently each time
        'record': folder / 'run',
        'snapshot_every': 600}
    values = [f'simulator.{name}={value}' for name, value in settings.items()
              ] + values
    command = [
        ROOT / 'tools/in_workspace', 'ros2', 'launch', 'launch/lance.launch.py',
        f'slot:={slot}', *WORDS, *others, f"set:={','.join(values)}"]
    folder.mkdir(parents=True)

    with open(folder / 'launch.log', 'w') as log:
        process = subprocess.Popen(
            list(map(str, command)), cwd=ROOT, stdout=log, stderr=log,
            env={**os.environ, 'LANCE_MISSION': str(folder / 'mission.json')},
            start_new_session=True)

        try:
            process.wait(STARTING_S + WALL_S_PER_S * seconds)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, 2)
            process.wait(20)

    return read_result(folder)

def read_result(folder):
    try:
        return {
            'truth': json.loads((folder / 'run/truth.json').read_text()),
            'mission': json.loads((folder / 'mission.json').read_text())}
    except FileNotFoundError as error:
        return {'problem': f'no {Path(error.filename).name}, see launch.log'}


def warnings_of(seeds, folder):
    """{warning: the seeds that had it}. Some change a run, such as weights that
    aren't there, and nobody reads the logs of runs that look fine."""
    found = {}

    for seed in seeds:
        log = (folder / f'seed-{seed}/launch.log').read_text(errors='replace')
        for node, text in dict.fromkeys(WARNING.findall(log)):
            found.setdefault(f'{node}: {text}', []).append(seed)

    return found

def points_of(truth):
    """By the guidebook, for what the simulator saw."""
    cycles = truth['cycles_completed']
    totals = {
        'berm_l': truth['berm_volume_l'],
        'robot_mass_kg': ROBOT_KG,
        'energy_wh': truth['power']['energy_wh'],
        'bandwidth_mbps': RADIO_MBPS,
        'cycles': cycles,
        'obstacle_contacts':
            truth['rock_contacts'] + truth['crater_crossings']}
    command = [
        ROOT / 'tools/in_workspace', ROOT / 'install/lance/lib/lance/score',
        *(f'{name}={value}' for name, value in totals.items())]
    done = subprocess.run(
        list(map(str, command)), capture_output=True, text=True, check=True)
    return json.loads(done.stdout)['total']

def furthest_step(mission):
    """The last task that it reached for the first time."""
    first = {}

    for step in mission:
        first.setdefault(step['task'], step)

    known = [
        name for name in
        ['idle', 'localize', 'drive to dig', 'dig', 'drive to dump', 'dump']
        if name in first]
    return first[known[-1]] if known else {'task': 'nothing', 'from_s': 0.}

def table_row(seed, result):
    if 'problem' in result:
        return [seed, result['problem']] + [''] * (len(TITLES) - 2)

    truth = result['truth']
    step = furthest_step(result['mission'])
    return [
        seed, step['task'], f"{step['from_s']:.0f}", f"{truth['dug_kg']:.1f}",
        f"{truth['berm_volume_l']:.1f}", truth['cycles_completed'],
        truth['rock_contacts'], truth['crater_crossings'],
        sum(step['why'] == OUT_OF_TIME for step in result['mission']),
        f"{truth['driven_m']:.1f}", f"{truth['longest_standstill_s']:.0f}",
        f"{truth['power']['energy_wh']:.1f}", f'{points_of(truth):.0f}']


def main():
    options = parse_arguments()
    seeds, others, values = sort_words(options.words)
    runs = RUNS / time.strftime('%Y-%m-%d_%H-%M-%S')
    slots = queue.Queue()

    for slot in range(1, options.jobs + 1):
        slots.put(slot)

    def run_one(seed):
        slot = slots.get()

        try:
            return run(
                seed, runs / f'seed-{seed}', slot, options, others, values)
        finally:
            slots.put(slot)

    print(f"| {' | '.join(TITLES)} |")
    print('| ---: |' + ' --- |' + ' ---: |' * (len(TITLES) - 2), flush=True)

    with ThreadPoolExecutor(options.jobs) as pool:
        for seed, result in zip(seeds, pool.map(run_one, seeds)):
            row = ' | '.join(map(str, table_row(seed, result)))
            print(f'| {row} |', flush=True)

    print()

    for warning, warned in warnings_of(seeds, runs).items():
        print(
            f"Warned in {len(warned)} of {len(seeds)}, first in seed {warned[0]}: {warning}")

    print(runs.relative_to(ROOT))


if __name__ == '__main__':
    main()
