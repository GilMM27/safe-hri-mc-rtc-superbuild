from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from scipy.spatial import ConvexHull

from smpl_nlf.human_scene import REGION_HULLS, clip_hull, create_human_scene, read_hull, write_sch_hull
from smpl_nlf.run import hardware_profiles, live_environment, load_live_profile


class LiveLauncherContracts(unittest.TestCase):
    def test_launcher_uses_articulated_pose_topic(self):
        with patch.dict('os.environ', {'SMPLH_CACHE': '/old-cache', 'SMPL_NLF_ROS_TOPIC': '/old/topic'}):
            env = live_environment('/nlf/test/human_pose', Path('/gui'))
        self.assertEqual(env['NLF_HUMAN_POSE_TOPIC'], '/nlf/test/human_pose')
        self.assertNotIn('SMPLH_CACHE', env)
        self.assertNotIn('SMPL_NLF_ROS_TOPIC', env)

    def test_display_uses_stock_hull_vertices(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root / 'convex').mkdir()
            (root / 'convex/LHandLink-ch.txt').write_text('3\n4 4 6\n0 0 0\n1 0 0\n0 1 0\n0 0 1\n')
            scene = root / 'human.xml'
            create_human_scene(root, {'left_hand': ['LHandLink']}, scene)
            xml = ET.parse(scene)
            body = xml.find('./worldbody/body')
            self.assertEqual(body.get('name'), 'LHandLink')
            self.assertEqual(body.get('mocap'), 'true')
            self.assertEqual(body.find('geom').get('contype'), '0')
            self.assertEqual(xml.find('./asset/mesh').get('vertex'), '0.0 0.0 0.0 1.0 0.0 0.0 0.0 1.0 0.0 0.0 0.0 1.0')


    def test_desktop_regions_cover_head_and_torso_at_splits(self):
        # Exercise the clipping planes even without human_description installed.
        for parent, low, high in (
            ('HeadLink', [-.072, -.092, -.057], [.146, .092, .178]),
            ('TorsoLink', [-.134, -.195, -.016], [.124, .195, .561]),
        ):
            points = np.array([[x, y, z] for x in (low[0], high[0])
                               for y in (low[1], high[1]) for z in (low[2], high[2])])
            hulls = [ConvexHull(clip_hull(points, **bounds))
                     for link, bounds in REGION_HULLS.values() if link == parent]
            samples = np.stack(np.meshgrid(*(np.linspace(a, b, 31)
                                             for a, b in zip(low, high))), -1).reshape(-1, 3)
            covered = np.zeros(len(samples), dtype=bool)
            for hull in hulls:
                covered |= np.all(samples @ hull.equations[:, :3].T + hull.equations[:, 3] <= 1e-10, axis=1)
            self.assertTrue(covered.all(), parent)

    def test_desktop_profile_and_generated_mesh_agree(self):
        profile = yaml.safe_load((Path(__file__).parents[1] / 'config/kinova_live.yaml').read_text())
        regions = profile['SSMPFL']['HumanConvexes']
        parameters = profile['constraints'][0]['Regions']
        self.assertEqual(set(regions), set(parameters))
        self.assertTrue(all(regions.values()))
        self.assertEqual({name for name, row in parameters.items() if row['ForceMaxN'] == 0},
                         {'face', 'skull_forehead', 'front_neck', 'left_foot', 'right_foot'})
        self.assertEqual(parameters['rear_neck']['ForceMaxN'], 150)
        self.assertEqual(parameters['rear_neck']['StiffnessNPerM'], 50000)
        self.assertTrue(all(row['DistanceMarginM'] == .05 for row in parameters.values()))
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root / 'convex').mkdir()
            points = np.array([[x, y, z] for x in (-.072, .146)
                               for y in (-.092, .092) for z in (-.057, .178)])
            write_sch_hull(root / 'convex/HeadLink-ch.txt', points)
            scene = root / 'human.xml'
            additional = create_human_scene(root, {'face': ['ISOFace']}, scene)
            self.assertEqual(additional['ISOFace']['Body'], 'HeadLink')
            sch = read_hull(Path(additional['ISOFace']['File']))
            mesh = ET.parse(scene).find('./asset/mesh')
            np.testing.assert_array_equal(sch, np.fromstring(mesh.get('vertex'), sep=' ').reshape(-1, 3))

    def test_hardware_and_viewer_share_hulls_without_a_second_filter(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            profile = yaml.safe_load((Path(__file__).parents[1] / 'config/kinova_live.yaml').read_text())
            profile['SSMPFL']['HumanAdditionalConvexes'] = {
                'ISOFace': {'Body': 'HeadLink', 'File': '/test/face-ch.txt'}
            }
            viewer = hardware_profiles(profile, root, root, {'kinova': {'ip': 'test-address'}})
            self.assertEqual(profile['Timestep'], .001)
            self.assertFalse(profile['IncludeHalfSitController'])
            self.assertFalse(profile['SSMPFL']['PauseOnTrackingLoss'])
            self.assertEqual(profile['SSMPFL']['PauseOnTrackingLoss'], viewer['SSMPFL']['PauseOnTrackingLoss'])
            self.assertTrue(profile['SSMPFL']['HumanKalmanFilter']['Enabled'])
            self.assertEqual(profile['SSMPFL']['HumanAdditionalConvexes'],
                             viewer['SSMPFL']['HumanAdditionalConvexes'])
            self.assertEqual(profile['constraints'][0]['Regions'],
                             viewer['constraints'][0]['Regions'])
            self.assertEqual(viewer['Plugins'], [])
            self.assertFalse(viewer['GUIServer']['Enable'])
            self.assertNotIn('Kortex', viewer)
            self.assertTrue((root / 'plugins/SMPLNLF.so').is_symlink())

    def test_hardware_profiles_preserve_shared_tracking_loss_policy(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            profile = load_live_profile(root)
            self.assertFalse(profile['SSMPFL']['PauseOnTrackingLoss'])
            profile['SSMPFL']['PauseOnTrackingLoss'] = True
            viewer = hardware_profiles(profile, root, root, {'kinova': {'ip': 'test-address'}})
            self.assertTrue(profile['SSMPFL']['PauseOnTrackingLoss'])
            self.assertTrue(viewer['SSMPFL']['PauseOnTrackingLoss'])

    def test_local_region_parameters_replace_defaults(self):
        with tempfile.TemporaryDirectory() as folder:
            directory = Path(folder)
            path = directory / 'KinovaPositionSSMPFLController.yaml'
            constraints = load_live_profile(directory)['constraints']
            defaults = constraints[0]['Regions']
            defaults['rear_neck']['ForceMaxN'] = 123
            path.write_text(yaml.safe_dump({'constraints': constraints}))
            self.assertEqual(load_live_profile(directory)['constraints'][0]['Regions']['rear_neck']['ForceMaxN'], 123)
            defaults.pop('face')
            path.write_text(yaml.safe_dump({'constraints': constraints}))
            with self.assertRaises(ValueError):
                load_live_profile(directory)
