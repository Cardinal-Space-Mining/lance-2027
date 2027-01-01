"""`lunasim doctor`: check this machine's setup and say how to fix what is missing."""

import importlib
import os
import platform
import sys

OK, MISSING, OPTIONAL = 'ok', 'MISSING', 'optional'

# How to install what an import error names. The CLI uses these too.
TK_HINT = (
    'Ubuntu: `sudo apt install python3-tk` and '
    "`python3 -m pip install --ignore-installed Pillow` (Ubuntu's Pillow lacks ImageTk); "
    'macOS: `brew install python-tk`'
)
ROS_HINT = (
    'source ROS (`source /opt/ros/lyrical/setup.bash`) and use a venv made with '
    '`python3 -m venv --system-site-packages`'
)
PACKAGE_HINT = 'run `python3 -m pip install -e .` in this environment'
INSTALL_HINTS = {
    'tkinter': TK_HINT,
    '_tkinter': TK_HINT,
    'ImageTk': TK_HINT,
    'rclpy': ROS_HINT,
    'rosgraph_msgs': ROS_HINT,
    'sensor_msgs': ROS_HINT,
    'numpy': PACKAGE_HINT,
    'scipy': PACKAGE_HINT,
    'PIL': PACKAGE_HINT,
}


def install_hint(error):
    """The fix for an ImportError, or None if it names nothing known."""
    text = str(error)
    for name, hint in INSTALL_HINTS.items():
        if error.name == name or f"'{name}'" in text:
            return hint
    return None


def report(status, what, detail=''):
    print(f'  {status:<9} {what:<14} {detail}')


def check_packages():
    for name in ('numpy', 'scipy', 'PIL'):
        try:
            module = importlib.import_module(name)
            report(OK, name, getattr(module, '__version__', ''))
        except ImportError:
            report(MISSING, name, PACKAGE_HINT)


def check_native():
    from . import native

    try:
        rebuilt = native.is_stale()
        native.load()
        report(OK, native.LIBRARY_PATH.name, 'built now' if rebuilt else str(native.LIBRARY_PATH))
    except (RuntimeError, OSError) as error:
        report(MISSING, native.LIBRARY_PATH.name, str(error).splitlines()[0])


def check_display():
    try:
        import tkinter  # noqa: F401

        from PIL import ImageTk  # noqa: F401
    except ImportError as error:
        report(MISSING, 'Tk', f'{error}. {TK_HINT}')
        return
    if os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY'):
        report(OK, 'display', 'lunasim live can open a window')
    else:
        report(OPTIONAL, 'display', 'no desktop: use `lunasim run` headless')


def check_cuda():
    from .gpu import cuda_backend

    if sys.platform == 'darwin':
        report(OPTIONAL, 'CUDA', 'not available on macOS: everything runs on the CPU')
        return
    try:
        report(OK, 'CUDA', cuda_backend.enable(verbose=False).summary())
    except (RuntimeError, OSError) as error:
        report(MISSING, 'CUDA', f'{error} Everything also runs with --cpu, more slowly.')


def check_ros():
    try:
        import rclpy  # noqa: F401

        report(OK, 'ROS 2', f'rclpy found ({os.environ.get("ROS_DISTRO", "distro unknown")})')
    except ImportError:
        report(
            OPTIONAL,
            'ROS 2',
            f'for `lunasim bridge`: {ROS_HINT}',
        )


def check_robot():
    from . import parameters

    report(OK, 'robot', f'{parameters.ROBOT} ({parameters.ROBOT_PATH.name}); --robot to change')
    if not parameters.LANCE_MAPPING:
        return
    if parameters.LANCE_TF_PATH:
        report(OK, 'lance config', f'mounts from {parameters.LANCE_TF_PATH}')
    else:
        report(
            OPTIONAL,
            'lance config',
            "tf.json not found: using the profile's copies. Set LUNASIM_LANCE_CONFIG",
        )


def check_cad():
    from . import assets
    from .parameters import ROBOT
    from .robot import robot_cad

    name = f'{ROBOT} CAD'
    reason = robot_cad.stale_reason()
    if (robot_cad.MODEL / 'model.sdf').exists():
        detail = f'{robot_cad.MODEL}' + (
            f' (cache rebuilt on first use: {reason})' if reason else ''
        )
        report(OK, name, detail)
    elif robot_cad.active_cache().exists():
        cache = robot_cad.active_cache()
        detail = f'cached in {cache.name}, {assets.describe(robot_cad.cache_source())}'
        report(OPTIONAL if reason else OK, name, f'{detail}: {reason}' if reason else detail)
    else:
        report(OPTIONAL, name, 'not found: a procedural robot is drawn')


def check_arena():
    from . import assets
    from .sim import arena_cad

    venue = arena_cad.read_venue()
    name = f'{venue["name"]} arena'
    folder = arena_cad.model_dir(venue)
    cache = arena_cad.active_cache(venue)
    reason = arena_cad.stale_reason(venue)
    if (folder / venue['world']).exists():
        detail = f'{folder}' + (f' (cache rebuilt on first use: {reason})' if reason else '')
        report(OK, name, detail)
    elif cache.exists():
        detail = f'cached in {cache.name}, {assets.describe(assets.cache_source(cache))}'
        report(OPTIONAL if reason else OK, name, f'{detail}: {reason}' if reason else detail)
    else:
        report(MISSING, name, 'meshes not cached: run `lunasim fetch-arena --download`')


def main(argv=None):
    if argv:
        print('usage: lunasim doctor', file=sys.stderr)
        return 2
    print(
        f'LunaSIM on {platform.system()} {platform.machine()}, Python {platform.python_version()}'
    )
    check_packages()
    check_native()
    check_display()
    check_cuda()
    check_ros()
    check_robot()
    check_cad()
    check_arena()
    return 0


if __name__ == '__main__':
    sys.exit(main())
