"""Translates a Foxglove layout of lance-2026 to our topics, with everything else
in it left as it is: panels, tabs, colours, cameras.

    python tools/foxglove/translate_layout.py OLD.json tools/foxglove/layout.json

layout.json beside this is the team's from May 2026. Yours looks different? Export
it from Foxglove, translate it, import the result. What has no counterpart any more
is left out and printed: the buttons that changed the robot's mode, for example,
because Foxglove may only look (config/launch.yaml).
"""
import argparse
import json
import re
from collections import defaultdict
from pathlib import Path

MOTORS = {
    'track_left': 0,
    'track_right': 1,
    'trencher': 2,
    'hopper_belt': 3,
    'hopper_act': 4,
    'hopper_act_left': 4
}
MOTOR_NAMES = [
    'track_left', 'track_right', 'trencher', 'hopper_belt', 'hopper_actuator']
STALLED = {
    'track_left': 'is_left_track_stalled',
    'track_right': 'is_right_track_stalled',
    'trencher': 'is_trencher_stalled'
}
# A field of TalonInfo: one of our MotorState
MOTOR_FIELDS = {
    'position': 'position_turns',
    'velocity': 'velocity_rps',
    'device_temp': 'temperature_c',
    'output_current': 'stator_current_a',
    'supply_current': 'supply_current_a',
    'status': 'is_connected',
    'enabled': 'is_connected'
}
# What a task of the old profiler is called now
STAGES = {
    'odometry': 'perception/odometry',
    'mapping': 'perception/map',
    'lidar_fiducial': 'perception/alignment',
    'traversibility': 'perception/terrain',
    'path_planning': 'autonomy/plan'
}
PERCEPTION = '/cardinal_perception'

# Whole paths. Those of motors, programs and stages are worked out below
PATHS = {
    '/lance/op_status': '/foxglove/operation',
    '/lance/op_status.data': '/foxglove/operation.data',
    '/lance/mc_state.data': '/control/state.in_command',
    '/lance/watchdog_status.data': '/control/state.mode',
    '/foxglove/control_state.data': '/control/state.mode',
    '/lance/net_latency.data': '/station/link.round_trip_ms',
    '/lance/collection_state/volume.data': '/control/state.hopper_load_kg',
    '/collection_state/volume.data': '/control/state.hopper_load_kg',
    '/lance/collection_state/offloaded_volume.data': '/station/stats.berm_l',
    '/foxglove/abs_total_supply_current.data': '/foxglove/supply_a.data',
    '/foxglove/power_metrics.total_current': '/foxglove/supply_a.data',
    '/foxglove/power_metrics.est_power': '/foxglove/power_w.data',
    '/foxglove/power_metrics.sum_energy': '/control/state.energy_used_wh',
    '/foxglove/power_metrics.bus_voltage': '/motors/states.bus_voltage_v',
    '/foxglove/power_metrics': '/motors/states',
    '/lance/telemetry': '/motors/states',
    '/lidar_image': '/foxglove/range',
    '/foxglove/lidar_image': '/foxglove/range',
    '/multiscan/lidar_scan': '/lidar/scan',
    '/redux/lidar_scan': '/lidar/scan',
    f'{PERCEPTION}/map_cloud.width': '/foxglove/map.width',
    f'{PERCEPTION}/pplan_map.width': '/foxglove/ground.width',
    f'{PERCEPTION}/metrics/trajectory_filter_stats.is_stable':
        '/perception/pose.is_aligned',
    f'{PERCEPTION}/metrics/trajectory_filter_stats.linear_error':
        '/perception/pose.position_error_m',
    f'{PERCEPTION}/metrics/trajectory_filter_stats.angular_error':
        '/perception/pose.heading_error_rad'
}
STAY_AS_THEY_ARE = re.compile(r'/(tf|clock|rosbag2_player)\b')

# In 3D panels, where several old topics may have become one
PICTURES = {
    '/multiscan/lidar_scan': 'scan',
    '/redux/lidar_scan': 'scan',
    f'{PERCEPTION}/filtered_scan': 'scan',
    f'{PERCEPTION}/lidar_odom/voxelized_scan': 'scan',
    f'{PERCEPTION}/fiducial_reflective_points': 'scan',
    f'{PERCEPTION}/map_cloud': 'map',
    f'{PERCEPTION}/lidar_odom/submap_cloud': 'map',
    f'{PERCEPTION}/traversability_points': 'ground',
    f'{PERCEPTION}/traversibility_points': 'ground',
    f'{PERCEPTION}/pplan_map': 'ground',
    f'{PERCEPTION}/planned_path': 'route',
    f'{PERCEPTION}/robot_planned_path': 'route',
    '/lance/traversal_path': 'route',
    '/arena_zones': 'arena',
    '/robot_description': 'robot',
    '/lance/markers': 'thoughts'
}
# Coloured by what the points are, and the map by its height
LOOKS = {
    'scan': {'colorMode': 'rgb', 'colorField': 'rgb'},
    'ground': {'colorMode': 'rgb', 'colorField': 'rgb', 'pointSize': 8},
    'map': {
        'colorMode': 'colormap', 'colorField': 'z', 'colorMap': 'turbo',
        'minValue': -0.3, 'maxValue': 0.5}
}
NEW_PICTURES = ['way', 'truth']  # there was nothing like them

STATES = {
    '/control/state.mode': ['Disabled', 'Teleop', 'Autonomy', 'Stopped'],
    '/control/state.in_command': ['Nobody', 'Operator', 'Autonomy']
}
MODE_COLOURS = ['#818181', '#33ff00', '#5400ff', '#ff0000']


def translate_motor(path, is_indicator):
    """/lance/track_left/info.velocity and the like."""
    match = re.match(r'/lance/(\w+)/(\w+)\.(\w+)$', path)
    if not match or match[1] not in MOTORS:
        return None

    name, topic, field = match.groups()
    number = MOTORS[name]
    motor = f'/motors/states.motors[{number}]'

    if topic.startswith('ctrl') and field == 'value':
        return f'/motors/commands.value[{number}]'
    if topic == 'info' and field == 'bus_voltage':
        return '/motors/states.bus_voltage_v'
    if topic == 'info' and field in MOTOR_FIELDS:
        return f'{motor}.{MOTOR_FIELDS[field]}'
    if topic == 'faults' and is_indicator:
        return f'/control/state.{STALLED[name]}'
    if topic == 'faults' and field.startswith('sticky'):
        return f'{motor}.past_faults'
    if topic == 'faults':
        return f'/foxglove/faults/{MOTOR_NAMES[number]}.data'

    return None

def time_of(stage):
    """How long a stage takes, from every program's /profile."""
    if not stage:
        return None

    program = stage.split('/')[0]
    return (
        f'/profile{{node=="{program}"}}.stages[:]{{name=="{stage}"}}.median_ms')

def translate(path, is_indicator=False):
    """What a path is called now, or None."""
    if path in PATHS:
        return PATHS[path]
    if STAY_AS_THEY_ARE.match(path):
        return path
    if path.endswith('/perception_latency.data'):
        return time_of('perception/scan')
    if path.startswith(('/multiscan/imu', '/redux/imu')):
        return re.sub('^/(multiscan|redux)/imu', '/lidar/imu', path)

    if match := re.match(r'/lance/stall_state/(\w+)/is_stalled', path):
        return f'/control/state.{STALLED[match[1]]}'
    if match := re.match(r'/profiling/tasks/(\w+)/dt\.data$', path):
        return time_of(STAGES.get(match[1]))
    if match := re.match(r'/(\w+)/process_stats\.(cpu|mem)_\w+$', path):
        program = {'multiscan_driver': 'lidar'}.get(match[1], 'perception')
        field = {'cpu': 'cpu_percent', 'mem': 'memory_mb'}[match[2]]
        return None if path.endswith('temp') else (
            f'/status{{node=="{program}"}}.{field}')

    return translate_motor(path, is_indicator)


class Translator:
    """One layout. `lost` collects what it had and ours hasn't."""

    def __init__(self, layout):
        self.layout = layout
        self.panels = {}
        self.lost = defaultdict(set)

    def look_up(self, path, kind):
        found = translate(path, kind == 'Indicator')
        if found is None and path:
            self.lost[path].add(kind)

        return found

    def run(self):
        tree = self.keep(self.layout['layout'])
        return {
            **self.layout,
            'configById': self.panels,
            'userNodes': {},
            'layout': tree
        }

    def keep(self, tree):
        """The part of a tree of panels that is left. Who loses the panel next
        to it gets its room."""
        if isinstance(tree, str):
            panel = self.panel(tree, self.layout['configById'].get(tree, {}))
            if panel is None:
                return None

            self.panels[tree] = panel
            return tree
        if not tree:
            return None

        first, second = self.keep(tree['first']), self.keep(tree['second'])
        if first and second:
            return {**tree, 'first': first, 'second': second}

        return first or second

    def panel(self, name, settings):
        """Its settings, or None if nothing of it is left."""
        kind = name.split('!')[0].split('.')[0]

        if kind == 'Tab':
            return self.tabs(settings)
        if kind in ('3D', 'Image'):
            return self.pictures(settings, kind)
        if kind in ('Plot', 'StateTransitions'):
            return self.series(settings, kind)

        return self.single(settings, kind)

    def tabs(self, settings):
        tabs = [
            {**tab, 'layout': self.keep(tab.get('layout'))}
            for tab in settings['tabs']]
        tabs = [tab for tab in tabs if tab['layout']]
        return tabs and {**settings, 'tabs': tabs, 'activeTabIdx': 0} or None

    def series(self, settings, kind):
        paths = {}

        for series in settings['paths']:
            path = self.look_up(series['value'], kind)
            if path is None or path in paths:
                continue

            paths[path] = {**series, 'value': path}

            if path in STATES:
                paths[path]['customStates'] = {
                    'type': 'discrete',
                    'states': [
                        {'value': str(number), 'label': label}
                        for number, label in enumerate(STATES[path])]
                }

        return {**settings, 'paths': list(paths.values())} if paths else None

    def pictures(self, settings, kind):
        settings = {**settings, 'topics': self.scene(settings['topics'])}

        if kind == 'Image':
            topic = settings['imageMode'].get('imageTopic', '')
            found = self.look_up(topic, kind)
            if found is None:
                return None

            settings['imageMode'] = {'imageTopic': found}

        return settings

    def scene(self, topics):
        ours = {}

        for topic, look in topics.items():
            picture = PICTURES.get(topic)
            if not picture:
                if look.get('visible'):
                    self.lost[topic].add('3D')

                continue

            before = ours.get(picture, {})
            if not before.get('visible'):
                ours[picture] = {**look, **LOOKS.get(picture, {})}

        for picture in NEW_PICTURES:
            ours[picture] = {'visible': True}

        return {f'/foxglove/{name}': look for name, look in ours.items()}

    def single(self, settings, kind):
        """A panel for one path, wherever that kind of panel keeps it."""
        settings = json.loads(json.dumps(settings))
        place = settings

        if kind == 'String Panel':
            place, key = settings['data'], 'topic'
        elif kind == 'Bar Display':
            key = 'topicField'
        else:
            key = {
                'Indicator': 'path',
                'RawMessages': 'topicPath',
                'CallService': 'serviceName'
            }.get(kind)
        if key is None:
            return None if kind == 'Button' else settings

        place[key] = self.look_up(place.get(key, ''), kind)
        if place[key] is None:
            return None

        if kind == 'Indicator' and place[key] in STATES:
            settings['rules'] = [
                {
                    'operator': '=', 'rawValue': str(number),
                    'color': MODE_COLOURS[number], 'label': label
                } for number, label in enumerate(STATES[place[key]])]

        return settings


def main():
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('old', type=Path)
    parser.add_argument('new', type=Path)
    options = parser.parse_args()

    translator = Translator(json.loads(options.old.read_text()))
    layout = translator.run()
    options.new.write_text(json.dumps(layout, indent=1) + '\n')

    before = len(translator.layout['configById'])
    print(f"{options.new}: {len(layout['configById'])} of {before} panels")
    print('Without a counterpart:')

    for path, kinds in sorted(translator.lost.items()):
        print(f"  {path} ({', '.join(sorted(kinds))})")


if __name__ == '__main__':
    main()
