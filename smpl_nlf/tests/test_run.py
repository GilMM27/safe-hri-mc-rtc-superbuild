from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

from smpl_nlf.human_scene import create_human_scene
from smpl_nlf.run import live_environment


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
