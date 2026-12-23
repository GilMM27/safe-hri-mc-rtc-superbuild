import json
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

import numpy as np

from smpl_nlf.run import hardware_sample_age, live_environment, stage_live_cache


class LiveLauncherContracts(unittest.TestCase):
    def test_hardware_timeout_uses_controller_configuration(self):
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            installed = root / 'lib/mc_controller/etc'
            user = root / '.config/mc_rtc/controllers'
            installed.mkdir(parents=True)
            user.mkdir(parents=True)
            name = 'KinovaPositionSSMPFLController.yaml'
            (installed / name).write_text('SSMPFL: {MaxSampleAgeSeconds: 0.25}')
            with patch('pathlib.Path.home', return_value=root):
                self.assertEqual(hardware_sample_age(root), 0.25)
                (user / name).write_text('SSMPFL: {MaxSampleAgeSeconds: 5}')
                self.assertEqual(hardware_sample_age(root), 5.0)

    def test_launcher_overrides_inherited_held_pose_policy(self):
        from unittest.mock import patch
        with patch.dict('os.environ', {'SMPL_LIVE_HOLD_FOR_CONTROL': '1',
                                       'SMPL_LIVE_TIMEOUT_S': '10',
                                       'SMPL_NLF_ROS_TOPIC': '/wrong/topic'}):
            env = live_environment(Path('/cache'), '/smpl_nlf/test/pose', Path('/run'), Path('/gui'))
        self.assertEqual(env['SMPL_LIVE_HOLD_FOR_CONTROL'], '1')
        self.assertEqual(env['SMPL_LIVE_TIMEOUT_S'], '5')
        self.assertEqual(env['SMPL_NLF_ROS_TOPIC'], '/smpl_nlf/test/pose')

    def test_staged_cache_publishes_validated_identity_before_startup(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            source = root / 'source'
            cache = root / 'staged'
            fit = root / 'fit'
            source.mkdir()
            fit.mkdir()
            parents = np.r_[0, np.arange(23)].astype(np.int32)
            rest = np.zeros((24, 3), np.float32)
            rest[:, 1] = np.arange(24, dtype=np.float32)
            faces = np.array([[0, 1, 2], [2, 3, 0]], np.int32)
            np.save(source / 'faces.npy', faces)
            (source / 'smplh_cache.bin').write_bytes(b'cache')

            mujoco = ET.Element('mujoco')
            asset = ET.SubElement(mujoco, 'asset')
            ET.SubElement(asset, 'mesh', name='surface', file='/old/path/surface.obj')
            world = ET.SubElement(mujoco, 'worldbody')
            for joint in range(1, 24):
                offset = rest[joint] - rest[parents[joint]]
                ET.SubElement(world, 'body', name=f'smplh_body_{joint}',
                              pos=' '.join(str(float(value)) for value in offset))
            ET.ElementTree(mujoco).write(source / 'human.xml')
            np.savez(fit / 'fit.npz', shape_betas=np.zeros(10, np.float32),
                     rest_joints=rest, faces=faces, parents=parents)
            (fit / 'metadata.json').write_text(json.dumps({'model': {'template_sha256': 'f' * 64}}))
            placement = root / 'placement.yaml'
            placement.write_text('camera_in_kinova_base:\n  position_m: [1, 0, 1]\n  rpy_deg: [0, 0, 0]\n')

            stage_live_cache(source, cache, fit, placement)

            self.assertRegex((cache / 'live_identity.txt').read_text(), r'[0-9a-f]{64}\n\Z')
            self.assertFalse((source / 'live_identity.txt').exists())
            staged = ET.parse(cache / 'human.xml').getroot()
            self.assertEqual(staged.find('./asset/mesh').get('file'), 'surface.obj')
            self.assertIsNotNone(staged.find("./worldbody/body[@name='camera_pose_marker']"))

            np.savez(fit / 'fit.npz', shape_betas=np.zeros(10, np.float32), rest_joints=rest,
                     faces=np.array([[0, 1, 3]], np.int32), parents=parents)
            rejected = root / 'rejected'
            with self.assertRaisesRegex(ValueError, 'topology'):
                stage_live_cache(source, rejected, fit, placement)
            self.assertFalse((rejected / 'live_identity.txt').exists())


if __name__ == '__main__':
    unittest.main()
