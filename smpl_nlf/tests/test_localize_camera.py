"""Camera extrinsic and physical ERP coordinate checks."""
import unittest
import json
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from smpl_nlf.fit import place
from smpl_nlf.localize_camera import erp_c0_rays, estimate_pose
from smpl_nlf.placement import BASE_FROM_LEVEL_C0, resolve_placement
from smpl_nlf.scene import set_camera_marker


class CameraLocalizationTest(unittest.TestCase):
    def test_known_pose_from_physical_erp_landmarks(self):
        pixels = np.array([[200, 300], [500, 800], [920, 420], [1300, 600],
                           [1700, 1000], [2100, 350], [2400, 750]], float)
        rays = erp_c0_rays(pixels, 2560, 1280)
        rotation = Rotation.from_euler('xyz', [14, -28, 42], degrees=True).as_matrix()
        center = np.array([1.2, -.5, 1.7])
        distances = np.array([1.5, 2.1, 2.8, 1.9, 3.2, 2.4, 1.8])
        points = center + distances[:, None] * (rays @ rotation.T)
        guess = Rotation.from_euler('xyz', [0, -20, 30], degrees=True).as_matrix()
        found_rotation, found_center, errors = estimate_pose(points, rays, guess)
        np.testing.assert_allclose(found_center, center, atol=1e-7)
        np.testing.assert_allclose(found_rotation, rotation, atol=1e-7)
        self.assertLess(np.max(errors), 1e-4)

    def test_erp_y_down_matches_physical_c0(self):
        rays = erp_c0_rays([[1279.5, 319.5], [1279.5, 959.5]], 2560, 1280)
        self.assertLess(rays[0, 1], 0)
        self.assertGreater(rays[1, 1], 0)

    def test_calibrated_translation_does_not_follow_first_pelvis(self):
        result = dict(valid=np.array([True]), joints=np.array([[[2., 0., 1.]]]),
                      vertices=np.array([[[2., 0., 1.]]]),
                      rest_joints=np.zeros((24, 3)), pose_rotvecs=np.zeros((1, 72)),
                      translation_m=np.array([[2., 0., 1.]]))
        metadata = place(result, dict(R_simulation_from_C0=np.eye(3).tolist(),
                                      t_simulation_from_C0_m=[.5, -.2, 1.],
                                      initial_torso_position_m=[10, 10, 10]))
        np.testing.assert_allclose(result['joints'][0, 0], [2.5, -.2, 2.])
        np.testing.assert_allclose(metadata['translation_m'], [.5, -.2, 1.])
        self.assertEqual(metadata['status'], 'calibrated_camera_extrinsic')

    def test_kinova_pose_rotation_and_fixed_human_placement(self):
        config = dict(camera_in_kinova_base=dict(position_m=[.8, 0, .15], rpy_deg=[0, 0, 90]))
        rotation, center, target = resolve_placement(config)
        np.testing.assert_allclose(rotation, Rotation.from_euler('z', 90, degrees=True).as_matrix()
                                   @ BASE_FROM_LEVEL_C0, atol=1e-12)
        np.testing.assert_allclose(center, [.8, 0, .15])
        self.assertIsNone(target)
        result = dict(valid=np.array([True]), joints=np.array([[[2., 0., 1.]]]),
                      vertices=np.array([[[2., 0., 1.]]]),
                      rest_joints=np.zeros((24, 3)), pose_rotvecs=np.zeros((1, 72)),
                      translation_m=np.array([[2., 0., 1.]]))
        metadata = place(result, config)
        np.testing.assert_allclose(result['joints'][0, 0], rotation @ [2., 0., 1.] + center)
        self.assertEqual(metadata['status'], 'configured_camera_extrinsic')

    def test_level_camera_axes_and_legacy_pelvis_anchor(self):
        config = json.loads((Path(__file__).parents[1] / 'config/kinova_camera_placement.example.json').read_text())
        rotation, center, target = resolve_placement(config)
        np.testing.assert_allclose(rotation @ [0, 0, 1], [1, 0, 0])
        np.testing.assert_allclose(rotation @ [1, 0, 0], [0, -1, 0])
        np.testing.assert_allclose(rotation @ [0, 1, 0], [0, 0, -1])
        np.testing.assert_allclose(center, [.8, 0, .15])
        self.assertIsNone(target)
        old = dict(R_simulation_from_C0=BASE_FROM_LEVEL_C0.tolist(),
                   initial_torso_position_m=[1, 0, 1])
        old_rotation, old_center, old_target = resolve_placement(old)
        np.testing.assert_allclose(old_rotation, rotation)
        self.assertIsNone(old_center)
        np.testing.assert_allclose(old_target, [1, 0, 1])

    def test_default_pose_marker_is_visible_and_noncolliding(self):
        import mujoco
        placement = json.loads((Path(__file__).parents[1] / 'config/kinova_camera_placement.example.json').read_text())
        with tempfile.TemporaryDirectory() as folder:
            model_path = Path(folder) / 'human.xml'
            model_path.write_text('<mujoco><worldbody/></mujoco>')
            set_camera_marker(model_path, placement)
            set_camera_marker(model_path, placement)  # Updating the pose is idempotent.
            model = mujoco.MjModel.from_xml_path(str(model_path))
            data = mujoco.MjData(model)
            mujoco.mj_forward(model, data)
            camera = model.body('camera_pose_marker').id
            np.testing.assert_allclose(data.xpos[camera], [.8, 0, .15])
            for name in ('camera_pose_center', 'camera_pose_x', 'camera_pose_y', 'camera_pose_z'):
                geom = model.geom(name).id
                self.assertEqual(model.geom_contype[geom], 0)
                self.assertEqual(model.geom_conaffinity[geom], 0)
                self.assertEqual(model.geom_group[geom], 2)
            self.assertEqual(model.ngeom, 4)
            set_camera_marker(model_path, dict(R_simulation_from_C0=BASE_FROM_LEVEL_C0.tolist(),
                                               initial_torso_position_m=[1, 0, 1]))
            self.assertIsNone(ET.parse(model_path).find(".//body[@name='camera_pose_marker']"))


if __name__ == '__main__':
    unittest.main()
