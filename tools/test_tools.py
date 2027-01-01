"""The tools themselves: only what has gone wrong, or would be expensive."""
import os
import subprocess
from pathlib import Path

from tools import data

ROOT = Path(__file__).resolve().parents[1]


def test_no_file_is_called_setup_py():
    """colcon runs every setup.py it finds. Ours once started a build, which ran
    colcon, which ran it again, without end."""
    folders = ['tools', 'src', 'msgs', 'launch', 'eval', 'models', 'dashboard']
    ours = [
        path for folder in folders
        for path in (ROOT / folder).rglob('setup.py')]
    assert not ours

def test_the_environment_drops_what_the_terminal_came_with():
    """With a venv active and /opt/ros sourced, the build took the computer's own
    Python, and programs would have loaded the computer's own ROS libraries."""
    names = [
        'AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'LD_LIBRARY_PATH',
        'PYTHONPATH', 'VIRTUAL_ENV']
    entered = subprocess.run(
        ['bash', '-c', '. tools/activate.sh && env'],
        cwd=ROOT,
        env={
            'PATH': os.environ['PATH'],
            'PIXI_PROJECT_ROOT': str(ROOT),
            'CONDA_PREFIX': '/ours',
            **{name: '/elsewhere/lib:/ours/lib' for name in names}
        },
        capture_output=True,
        text=True,
        check=True).stdout

    assert '/elsewhere' not in entered
    assert '/ours/lib' in entered

def test_a_download_that_differs_is_refused(tmp_path, monkeypatch):
    source = tmp_path / 'file.bin'
    source.write_bytes(b'not what the catalog says')
    entry = {
        'about': 'x',
        'file': 'file.bin',
        'mb': 0,
        'sha256': '0' * 64,
        'url': source.as_uri()
    }
    monkeypatch.setattr(data, 'STORE', tmp_path / 'store')
    monkeypatch.setattr(data, 'load', lambda: {'files': {'one': entry}})

    try:
        data.get(['one'])
    except SystemExit as error:
        assert 'not the file' in str(error)
    else:
        raise AssertionError('took a wrong file')

    assert not data.path_of('one', entry).exists()
