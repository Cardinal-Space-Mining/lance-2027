"""The CAD importer places every link of a body by its SDF pose (LS-39, #39).

LANCE-2 draws one mesh per body. LANCE-1 spreads its chassis over base_link,
frame_link and two track links, some with several meshes, and hangs its hopper
from frame_link. A small synthetic model with the same shape checks that.
"""

import shutil
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from lunasim.robot import robot_cad

# One triangle, 0.1 m on a side, at the link origin.
TRIANGLE = '0 0 0 0.1 0 0 0 0.1 0'

DAE = """<?xml version="1.0"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset><unit meter="1"/><up_axis>Z_UP</up_axis></asset>
  <library_effects><effect id="paint-effect"><profile_COMMON><technique>
    <lambert><diffuse><color>0.8 0.2 0.1 1</color></diffuse></lambert>
  </technique></profile_COMMON></effect></library_effects>
  <library_materials><material id="paint">
    <instance_effect url="#paint-effect"/></material></library_materials>
  <library_geometries><geometry id="shape"><mesh>
    <source id="shape-positions"><float_array count="9">{vertices}</float_array></source>
    <vertices id="shape-vertices"><input semantic="POSITION" source="#shape-positions"/></vertices>
    <triangles material="paint" count="1">
      <input semantic="VERTEX" source="#shape-vertices" offset="0"/><p>0 1 2</p>
    </triangles>
  </mesh></geometry></library_geometries>
  <library_visual_scenes><visual_scene id="scene">
    <node name="{label}"><matrix>1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1</matrix>
      <instance_geometry url="#shape"><bind_material><technique_common>
        <instance_material symbol="paint" target="#paint"/>
      </technique_common></bind_material></instance_geometry>
    </node>
  </visual_scene></library_visual_scenes>
</COLLADA>
"""

SDF = """<?xml version="1.0"?>
<sdf version="1.10"><model name="test">
  <link name="base_link">
    <visual name="tags"><geometry><mesh><uri>meshes/tags.dae</uri></mesh></geometry></visual>
  </link>
  <link name="frame_link"><pose relative_to="base_link">0 0 0.1 0 0 0</pose>
    <visual name="frame"><geometry><mesh><uri>meshes/frame.dae</uri></mesh></geometry></visual>
    <visual name="plate"><geometry><mesh><uri>meshes/plate.dae</uri></mesh></geometry></visual>
    <visual name="again"><geometry><mesh><uri>meshes/plate.dae</uri></mesh></geometry></visual>
  </link>
  <link name="track_link"><pose relative_to="frame_link">0.2 0.3 0 0 0 0</pose>
    <visual name="track"><geometry><mesh><uri>meshes/track.dae</uri></mesh></geometry></visual>
  </link>
  <link name="hopper_link"><pose relative_to="frame_link">-0.4 0 0.2 0 -0.25 0</pose>
    <visual name="hopper"><geometry><mesh><uri>meshes/hopper.dae</uri></mesh></geometry></visual>
  </link>
</model></sdf>
"""

LINKS = {'base': ['base_link', 'frame_link', 'track_link'], 'hopper': ['hopper_link']}


def write_model(folder):
    (folder / 'meshes').mkdir()
    (folder / 'model.sdf').write_text(SDF)
    for name in ('tags', 'frame', 'plate', 'track', 'hopper'):
        dae = DAE.format(vertices=TRIANGLE, label=f'{name} part')
        # Pad past the size check that rejects Git LFS placeholders.
        (folder / 'meshes' / f'{name}.dae').write_text(dae + ' ' * 1024)


class RobotCadTest(unittest.TestCase):
    def setUp(self):
        self.folder = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.folder)
        write_model(self.folder)
        patches = {
            'LINKS': LINKS,
            'HINGED_LINK': 'hopper',
            'MOVING_PARTS': {},
            'SKIPPED_PREFIXES': (),
            'CACHE': self.folder / 'cache.npz',
        }
        for name, value in patches.items():
            patcher = mock.patch.object(robot_cad, name, value)
            patcher.start()
            self.addCleanup(patcher.stop)

    def test_links_are_placed_in_their_body_frame(self):
        with mock.patch('builtins.print'):
            robot_cad.convert(self.folder, source='{"test": 1}')
        with np.load(self.folder / 'cache.npz') as cache:
            base, hopper, pivot = cache['base'], cache['hopper'], cache['pivot']
        # tags, frame, the plate once, the track: one triangle each.
        self.assertEqual(len(base), 4)
        first_corners = base[:, :3]
        np.testing.assert_allclose(
            first_corners, [[0, 0, 0], [0, 0, 0.1], [0, 0, 0.1], [0.2, 0.3, 0.1]], atol=1e-6
        )
        # The hinged body stays in its own frame; its pose becomes the pivot.
        np.testing.assert_allclose(hopper[0, :9], [0, 0, 0, 0.1, 0, 0, 0, 0.1, 0], atol=1e-6)
        np.testing.assert_allclose(pivot, [-0.4, 0, 0.3], atol=1e-12)

    def test_link_files_lists_each_mesh_once(self):
        names = [path.name for path in robot_cad.link_files(self.folder)]
        self.assertEqual(
            names, ['model.sdf', 'tags.dae', 'frame.dae', 'plate.dae', 'track.dae', 'hopper.dae']
        )

    def test_pose_composes_rotation(self):
        import xml.etree.ElementTree as ET

        sdf = ET.parse(self.folder / 'model.sdf').getroot()
        pose = robot_cad.link_pose(sdf, 'hopper_link')
        # Pitch -0.25 turns the link's +x upward.
        tip = pose @ [1, 0, 0, 1]
        np.testing.assert_allclose(tip[:3], [-0.4 + np.cos(0.25), 0, 0.3 + np.sin(0.25)])


class CorrectionTest(unittest.TestCase):
    """What a profile's cad.corrections does to a part of the CAD."""

    CORNERS = np.array([[1.0, 0.0, 0.0], [1.0, 0.2, 0.0], [1.0, 0.0, 0.1]])

    def places(self, label, **change):
        return robot_cad.corrected(label, self.CORNERS, [change])

    def test_leaves_parts_out_and_moves_them(self):
        self.assertEqual(self.places('spacer', drop=['spacer']), [])
        (moved,) = self.places('motor', move=['motor'], by_m=[0.1, 0, 0])
        np.testing.assert_allclose(moved, self.CORNERS + [0.1, 0, 0])
        (same,) = self.places('plate', drop=['spacer'], move=['motor'], by_m=[1, 0, 0])
        self.assertIs(same, self.CORNERS)

    def test_copies_what_lies_in_a_box_turned_to_another_place(self):
        copy = dict(
            names=['gear'],
            copy_within_m=[[0.9, -0.1, -0.1], [1.1, 0.3, 0.2]],
            turns_deg=[0, -90],
            from_m=[1, 0, 0],
            to_m=[5, 5, 5],
        )
        first, second = self.places('gear 16T', **copy)
        self.assertIs(first, self.CORNERS)
        np.testing.assert_allclose(second, [[5, 5, 5], [5.2, 5, 5], [5, 5, 5.1]])
        self.assertEqual(len(self.places('shaft', **copy)), 1)
        upright = self.places('gear 16T', **copy | dict(turns_deg=[90, -90]))[1]
        np.testing.assert_allclose(upright, [[5, 5, 5], [5.2, 5, 5], [5, 4.9, 5]])
        copy['copy_within_m'][1][1] = 0.1  # part of it sticks out
        self.assertEqual(len(self.places('gear 16T', **copy)), 1)


if __name__ == '__main__':
    unittest.main()
