"""Runs the tests and holds them to their time budget (docs/design/testing.md).

    pixi run test           fast ones: C++, Python, dashboard. Under a minute
    pixi run test-slow      slow ones
    pixi run test link      only those with "link" in their name
"""
import os
import subprocess
import sys
import time
from pathlib import Path
from xml.etree import ElementTree

ROOT = Path(__file__).resolve().parents[2]
BUILD = ROOT / 'build/lance'

FAST_BUDGET_S = 60
FAST_CASE_S = 1
SLOW_BUDGET_S = 300
MOST_SLOW_TESTS = 20

PYTEST_FOUND_NONE = 5


def cpp_suite(is_slow, words):
    jobs = max(1, (os.cpu_count() or 2) // 2)
    command = ['ctest', '--test-dir', BUILD, '--parallel', jobs]
    command += ['--label-regex', 'slow' if is_slow else 'fast']
    command += ['--output-on-failure', '--no-tests=ignore']

    if words:
        command += ['--tests-regex', '|'.join(words)]

    return command

def python_suite(is_slow, words):
    command = [sys.executable, '-m', 'pytest', '-q']
    command += ['-m', 'slow' if is_slow else 'not slow']

    if words:
        command += ['-k', ' or '.join(words)]

    return command + ['launch', 'tools', 'eval']

def dashboard_suite():
    files = sorted((ROOT / 'dashboard').glob('test_*.mjs'))
    return ['node', '--test', *files]


def start(command):
    """Starts a suite, with what was just built visible to it."""
    return subprocess.Popen(
        [str(ROOT / 'tools/in_workspace'), *map(str, command)],
        cwd=ROOT,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True
    )

def has_passed(name, process):
    """Waits for a suite and prints its last line, or all of it if it failed."""
    output = process.communicate()[0].strip()
    code = process.returncode
    is_ok = code == 0 or (name == 'Python' and code == PYTEST_FOUND_NONE)

    last_line = output.splitlines()[-1] if output else ''
    print(f"{'ok' if is_ok else 'FAILED':6} {name}: {last_line}")
    if not is_ok:
        print(output)

    return is_ok


def refuse_slow_cases():
    """Fast C++ cases that took too long, by their own clock: starting up
    doesn't count, so a busy computer doesn't make them fail."""
    for file in (BUILD / 'test_results/lance').glob('*.gtest.xml'):
        for case in ElementTree.parse(file).iter('testcase'):
            seconds = float(case.get('time', 0))
            if seconds > FAST_CASE_S:
                sys.exit(
                    f"{case.get('classname')}.{case.get('name')} took "
                    f'{seconds:.1f} s. Fast tests stay under {FAST_CASE_S} s: '
                    'speed it up, or mark it SLOW')

def refuse_over_budget(took_s, is_slow):
    budget_s = SLOW_BUDGET_S if is_slow else FAST_BUDGET_S
    print(f'{took_s:.0f} s of {budget_s}')
    if took_s > budget_s:
        sys.exit(
            'Over budget. Drop, merge or speed up a test: '
            'docs/design/testing.md')

    num_slow = (ROOT / 'src/CMakeLists.txt').read_text().count(' SLOW ')
    if num_slow > MOST_SLOW_TESTS:
        sys.exit(f'{num_slow} slow tests, {MOST_SLOW_TESTS} are allowed')


def main():
    is_slow = '--slow' in sys.argv
    words = [word for word in sys.argv[1:] if not word.startswith('-')]

    suites = {
        'C++': cpp_suite(is_slow, words),
        'Python': python_suite(is_slow, words)
    }

    if not is_slow and not words:
        suites['dashboard'] = dashboard_suite()

    began = time.time()
    running = {name: start(command) for name, command in suites.items()}
    results = [has_passed(name, process) for name, process in running.items()]
    took_s = time.time() - began

    if not is_slow:
        refuse_slow_cases()

    refuse_over_budget(took_s, is_slow)
    sys.exit(not all(results))


if __name__ == '__main__':
    main()
