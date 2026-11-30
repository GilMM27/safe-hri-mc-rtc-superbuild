"""Estimate the physical ERP camera pose from measured scene landmarks."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from .placement import resolve_placement


def erp_c0_rays(pixels, width, height):
    """Pixel centers in the physical ERP -> metric C0 directions (y down)."""
    pixels = np.asarray(pixels, dtype=float)
    if width != 2 * height or height < 1 or pixels.ndim != 2 or pixels.shape[1] != 2:
        raise ValueError('Expected Nx2 pixels in a nonempty 2:1 physical ERP')
    if not np.isfinite(pixels).all() or np.any(pixels < 0) or np.any(pixels >= [width, height]):
        raise ValueError('ERP pixel is outside the image')
    yaw = 2 * np.pi * ((pixels[:, 0] + .5) / width - .5)
    pitch = np.pi * (.5 - (pixels[:, 1] + .5) / height)
    return np.column_stack((np.cos(pitch) * np.sin(yaw), -np.sin(pitch),
                            np.cos(pitch) * np.cos(yaw)))


def estimate_pose(points, rays, initial_rotation):
    """Fit p_scene = R_scene_from_C0 @ p_C0 + camera_center_scene."""
    points = np.asarray(points, dtype=float)
    rays = np.asarray(rays, dtype=float)
    if points.shape != rays.shape or points.ndim != 2 or points.shape[1] != 3 or len(points) < 4:
        raise ValueError('At least four 3D scene points and corresponding ERP pixels are required')
    if not np.isfinite(points).all() or not np.isfinite(rays).all():
        raise ValueError('Landmarks must be finite')
    if np.linalg.matrix_rank(points - points.mean(axis=0), tol=1e-5) < 2:
        raise ValueError('Landmarks need spatial separation')
    rays = rays / np.linalg.norm(rays, axis=1)[:, None]

    def initial_center(rotation):
        directions = rays @ rotation.T
        projections = np.eye(3) - directions[:, :, None] * directions[:, None, :]
        return np.linalg.lstsq(projections.reshape(-1, 3),
                               np.einsum('nij,nj->ni', projections, points).ravel(), rcond=None)[0]

    def residual(parameters):
        directions = rays @ Rotation.from_rotvec(parameters[:3]).as_matrix().T
        vectors = points - parameters[3:]
        return (directions - vectors / np.linalg.norm(vectors, axis=1).clip(min=1e-9)[:, None]).ravel()

    base = Rotation.from_matrix(np.asarray(initial_rotation, dtype=float))
    starts = [base]
    # The initial orientation is a rough guess; these starts cover large yaw errors.
    starts += [Rotation.from_euler('z', angle, degrees=True) * base
               for angle in (90, 180, 270)]
    solutions = []
    for start in starts:
        matrix = start.as_matrix()
        x0 = np.r_[start.as_rotvec(), initial_center(matrix)]
        fit = least_squares(residual, x0, max_nfev=1000)
        if fit.success:
            solutions.append(fit)
    if not solutions:
        raise ValueError('Camera pose optimization did not converge')
    best = min(solutions, key=lambda fit: np.linalg.norm(fit.fun))
    rotation = Rotation.from_rotvec(best.x[:3]).as_matrix()
    center = best.x[3:]
    estimated = rays @ rotation.T
    actual = points - center
    actual /= np.linalg.norm(actual, axis=1)[:, None]
    errors = np.degrees(np.arccos(np.clip(np.sum(estimated * actual, axis=1), -1, 1)))
    if np.any(np.sum(estimated * actual, axis=1) <= 0):
        raise ValueError('A landmark landed behind its observed camera ray')
    return rotation, center, errors


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--landmarks', type=Path, required=True,
                        help='JSON with image_width, image_height, and landmarks: [{pixel_xy, scene_xyz_m}, ...]')
    parser.add_argument('--placement', type=Path, required=True,
                        help='Existing placement.json, used as the initial orientation')
    parser.add_argument('--output', type=Path, required=True, help='New calibrated placement JSON')
    args = parser.parse_args()
    if args.output.exists():
        parser.error('Output already exists; review results before replacing a placement')
    data = json.loads(args.landmarks.read_text())
    landmarks = data['landmarks']
    rays = erp_c0_rays([row['pixel_xy'] for row in landmarks],
                       data['image_width'], data['image_height'])
    points = np.asarray([row['scene_xyz_m'] for row in landmarks], dtype=float)
    placement = json.loads(args.placement.read_text())
    initial_rotation, _, _ = resolve_placement(placement)
    rotation, center, errors = estimate_pose(points, rays, initial_rotation)
    result = dict(R_simulation_from_C0=rotation.tolist(),
                  t_simulation_from_C0_m=center.tolist(),
                  calibration=dict(method='physical_erp_scene_landmarks',
                                   source=str(args.landmarks.resolve()),
                                   landmark_count=len(landmarks),
                                   angular_errors_deg=errors.tolist(),
                                   rms_angular_error_deg=float(np.sqrt(np.mean(errors**2))),
                                   max_angular_error_deg=float(np.max(errors))))
    args.output.write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
