"""Camera C0 to Kinova-base placement shared by live and offline fitting."""

import numpy as np
from scipy.spatial.transform import Rotation


# A level camera whose ERP center ray (+C0 z) points along Kinova +X.
# C0 image right points -Y, and image down points -Z.
BASE_FROM_LEVEL_C0 = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])


def load_placement(path):
    """Read a camera placement mapping."""
    import yaml

    configuration = yaml.safe_load(path.read_text())
    if not isinstance(configuration, dict):
        raise ValueError(f'Expected a camera placement mapping in {path}')
    return configuration


def resolve_placement(configuration):
    """Return (scene_from_C0 rotation, translation or None, pelvis target or None)."""
    if 'camera_in_kinova_base' in configuration:
        if any(key in configuration for key in ('R_simulation_from_C0', 't_simulation_from_C0_m',
                                                'initial_torso_position_m')):
            raise ValueError('Use either camera_in_kinova_base or legacy placement fields')
        camera = configuration['camera_in_kinova_base']
        position = np.asarray(camera['position_m'], dtype=float)
        rpy = np.asarray(camera['rpy_deg'], dtype=float)
        if position.shape != (3,) or rpy.shape != (3,) or not np.isfinite(position).all() or not np.isfinite(rpy).all():
            raise ValueError('Camera position and roll/pitch/yaw must be finite triples')
        rotation = Rotation.from_euler('xyz', rpy, degrees=True).as_matrix() @ BASE_FROM_LEVEL_C0
        return rotation, position, None

    rotation = np.asarray(configuration['R_simulation_from_C0'], dtype=float)
    if (rotation.shape != (3, 3) or not np.isfinite(rotation).all()
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(rotation), 1, atol=1e-6)):
        raise ValueError('Camera rotation must be a finite proper 3x3 matrix')
    if 't_simulation_from_C0_m' in configuration:
        translation = np.asarray(configuration['t_simulation_from_C0_m'], dtype=float)
        if translation.shape != (3,) or not np.isfinite(translation).all():
            raise ValueError('Camera translation must be a finite triple')
        return rotation, translation, None
    target = np.asarray(configuration['initial_torso_position_m'], dtype=float)
    if target.shape != (3,) or not np.isfinite(target).all():
        raise ValueError('Initial torso position must be a finite triple')
    return rotation, None, target
