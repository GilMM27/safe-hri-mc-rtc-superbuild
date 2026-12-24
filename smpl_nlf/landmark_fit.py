"""Fit the human_description kinematic tree to NLF joint observations."""

import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .observations import sanitize


# SMPL landmark IDs from the existing NLF query table. Use the origin of
# intermediate URDF links where it defines the anatomical joint centre.
LANDMARK_LINKS = {
    0: 'HipsLink',
    1: 'torso2lleg_1',
    2: 'torso2rleg_1',
    4: 'LShinLink',
    5: 'RShinLink',
    7: 'shin2lankle_1',
    8: 'shin2rankle_1',
    12: 'torso2head_1',
    16: 'torso2lshoulder_1',
    17: 'torso2rshoulder_1',
    18: 'LElbowLink',
    19: 'RElbowLink',
    20: 'forearm2lwrist_1',
    21: 'forearm2rwrist_1',
}


def _vector(element, attribute, default):
    return np.fromstring(element.get(attribute, default) if element is not None else default, sep=' ')


class LandmarkFitter:
    """Estimate floating-base and link coordinates without a surface model."""

    def __init__(self, urdf):
        joints = {joint.find('child').get('link'): joint for joint in ET.parse(urdf).getroot().findall('joint')}
        self._chain = []
        self._indices = np.array(list(LANDMARK_LINKS))
        self.joint_names = []
        lower = [-np.inf] * 6
        upper = [np.inf] * 6
        ancestors = {'base_link': ()}

        def add_link(link):
            if link in ancestors:
                return
            joint = joints[link]
            parent = joint.find('parent').get('link')
            add_link(parent)
            origin = joint.find('origin')
            offset = _vector(origin, 'xyz', '0 0 0')
            rotation = Rotation.from_euler('xyz', _vector(origin, 'rpy', '0 0 0')).as_matrix()
            index = None
            axis = None
            if joint.get('type') == 'revolute':
                index = len(lower)
                limit = joint.find('limit')
                lower.append(float(limit.get('lower')))
                upper.append(float(limit.get('upper')))
                axis = _vector(joint.find('axis'), 'xyz', '1 0 0')
                axis /= np.linalg.norm(axis)
                self.joint_names.append(joint.get('name'))
            elif joint.get('type') != 'fixed':
                raise ValueError(f'Unsupported joint in landmark chain: {joint.get("name")}')
            self._chain.append((link, parent, offset, rotation, index, axis))
            ancestors[link] = ancestors[parent] if index is None else (*ancestors[parent], index)

        for link in LANDMARK_LINKS.values():
            add_link(link)
        self._ancestors = [ancestors[link] for link in LANDMARK_LINKS.values()]
        self._bounds = (np.array(lower), np.array(upper))
        self.nominal = np.clip(np.zeros(len(lower)), *self._bounds)

    def _kinematics(self, coordinates):
        frames = {'base_link': (coordinates[:3], Rotation.from_rotvec(coordinates[3:6]).as_matrix())}
        axes = {}
        for link, parent, offset, rotation, index, axis in self._chain:
            parent_position, parent_rotation = frames[parent]
            position = parent_position + parent_rotation @ offset
            orientation = parent_rotation @ rotation
            if index is not None:
                axes[index] = (position, orientation @ axis)
                orientation = orientation @ Rotation.from_rotvec(axis * coordinates[index]).as_matrix()
            frames[link] = (position, orientation)
        return np.stack([frames[link][0] for link in LANDMARK_LINKS.values()]), axes

    def landmarks(self, coordinates):
        return self._kinematics(coordinates)[0]

    def _jacobian(self, coordinates):
        points, axes = self._kinematics(coordinates)
        jacobian = np.zeros((len(points), 3, len(coordinates)))
        jacobian[:, :, :3] = np.eye(3)
        rotation = Rotation.from_rotvec(coordinates[3:6]).as_matrix()
        for column in range(3, 6):
            shifted = coordinates[3:6].copy()
            shifted[column - 3] += 1e-6
            delta = Rotation.from_rotvec(shifted).as_matrix() @ rotation.T
            jacobian[:, :, column] = (points - coordinates[:3]) @ ((delta - np.eye(3)) / 1e-6).T
        for i, (point, indices) in enumerate(zip(points, self._ancestors)):
            if indices:
                origins, directions = zip(*(axes[index] for index in indices))
                jacobian[i][:, indices] = np.cross(directions, point - origins).T
        return jacobian

    def fit(self, positions, uncertainty, previous=None):
        if np.shape(positions) != (24, 3):
            raise ValueError('Expected 24 NLF landmarks')
        points, weights = sanitize(positions, uncertainty)
        targets = points[self._indices]
        weights = weights[self._indices]
        used = weights > 0
        if np.count_nonzero(used) < 4 or np.linalg.matrix_rank(targets[used] - targets[used].mean(axis=0)) < 2:
            raise ValueError('Insufficient NLF landmarks')
        scale = np.sqrt(weights[used] / weights[used].max())[:, None]
        initial = self.nominal.copy() if previous is None else previous.copy()
        if previous is None:
            initial[:3] = np.average(targets[used] - self.landmarks(initial)[used], axis=0, weights=weights[used])

        def residual(coordinates):
            position = (self.landmarks(coordinates)[used] - targets[used]) * scale
            return np.r_[position.ravel(), 0.005 * (coordinates[6:] - self.nominal[6:])]

        regularization = np.eye(len(initial))[6:] * 0.005

        def jacobian(coordinates):
            position = self._jacobian(coordinates)[used] * scale[:, :, None]
            return np.vstack((position.reshape(-1, len(initial)), regularization))

        result = least_squares(residual, initial, jac=jacobian, bounds=self._bounds, max_nfev=30)
        if not result.success or not np.isfinite(result.x).all():
            raise ValueError('NLF landmark fit did not converge')
        return result.x


def main():
    import argparse
    from pathlib import Path
    import time

    from .fit import load_recording
    from .placement import load_placement, resolve_placement

    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('recording', 'urdf', 'placement', 'output'):
        parser.add_argument('--' + name, required=True, type=Path)
    parser.add_argument('--topic', help='Stream the recorded landmarks to a running desktop simulator; output is a metrics log')
    args = parser.parse_args()

    _, timestamps, _, joints, _, uncertainty = load_recording(args.recording, landmarks_only=True)
    if args.topic:
        from .live import LiveLandmarkTracker

        tracker = LiveLandmarkTracker(args.urdf, load_placement(args.placement), args.topic, args.output)
        try:
            time.sleep(0.5)  # Allow ROS discovery before the first source frame.
            started = time.monotonic()
            for stamp, points, errors in zip(timestamps, joints, uncertainty):
                deadline = started + stamp - timestamps[0]
                time.sleep(max(0., deadline - time.monotonic()))
                tracker.submit(dict(smpl_joints_camera_m=points, smpl_joints_uncertainty=errors),
                               np.eye(3), stamp, deadline)
        finally:
            tracker.close()
        return

    rotation, translation, initial_target = resolve_placement(load_placement(args.placement))
    fitter = LandmarkFitter(args.urdf)
    coordinates = np.full((len(timestamps), len(fitter.nominal)), np.nan)
    previous = None
    for index, (points, errors) in enumerate(zip(joints, uncertainty)):
        points = points @ rotation.T
        offset = translation
        if offset is None:
            if not np.isfinite(points[0]).all():
                previous = None
                continue
            offset = initial_target - points[0]
        try:
            previous = fitter.fit(points + offset, errors, previous)
        except ValueError:
            previous = None
            continue
        translation = offset
        coordinates[index] = previous
    valid = np.isfinite(coordinates).all(axis=1)
    if not valid.any():
        parser.error('No frames produced a valid articulated fit')
    np.savez_compressed(args.output, timestamps=timestamps, coordinates=coordinates,
                        valid=valid, joint_names=fitter.joint_names)


if __name__ == '__main__':
    main()
