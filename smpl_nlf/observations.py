"""Dense query contract. Tracking observations retain their original ordering."""
import numpy as np

DENSE_KEYS = ('smpl_vertices_camera_m', 'smpl_vertices_uncertainty',
              'smpl_joints_camera_m', 'smpl_joints_uncertainty')


def dense_runtime(base, regressor, input_value_range=None, *, landmarks_only=False):
    class DenseSMPLRuntime(base):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            if input_value_range is not None:
                self.input_value_range = input_value_range

        def additional_canonical_points(self, canonical_root):
            groups = super().additional_canonical_points(canonical_root)
            if len(groups) != 1:
                raise ValueError('Expected a single packed tracking query')
            canonical = np.load(canonical_root/'smpl.npy').astype(np.float32)
            if canonical.shape != (6890,3) or regressor.shape != (24,6890):
                raise ValueError('Unsupported canonical SMPL query dimensions')
            self.tracking_count = len(groups[0][1])
            queries = (groups[0][1], regressor @ canonical) if landmarks_only else (
                groups[0][1], canonical, regressor @ canonical)
            return ((groups[0][0], np.concatenate(queries)),)

        def marker_only_prediction_specs(self, additional_groups):
            dense = () if landmarks_only else (('smpl_vertices', 6890),)
            return (*super().marker_only_prediction_specs(additional_groups), *dense, ('smpl_joints', 24))

        def infer(self, *args, **kwargs):
            result, timing = super().infer(*args, **kwargs)
            packed = 'biomechanics_and_body_box_support'
            for suffix, source in (('_camera_m','joints_camera_m'),
                                   ('2d_tangent_px','joints2d_tangent_px'),
                                   ('_uncertainty','joint_uncertainty')):
                key = packed+suffix
                values = np.asarray(result[key] if key in result else result[source])
                start = self.tracking_count
                joint_start = start if landmarks_only else start + 6890
                if len(values) != joint_start + 24:
                    raise ValueError('Dense query output length mismatch')
                if not landmarks_only:
                    result['smpl_vertices'+suffix] = values[start:joint_start].copy()
                result['smpl_joints'+suffix] = values[joint_start:].copy()
                if self.vertex_count == 0:
                    result[source] = values[:start].copy()
            return result, timing
    return DenseSMPLRuntime


def sanitize(points, uncertainty):
    points = np.asarray(points, dtype=np.float32)
    uncertainty = np.asarray(uncertainty, dtype=np.float32)
    if uncertainty.shape != points.shape[:-1]:
        raise ValueError('Uncertainty must contain one scalar per query')
    good = np.isfinite(points).all(-1) & np.isfinite(uncertainty) & (uncertainty >= 0) & (uncertainty <= .8)
    weights = np.where(good, 1/np.maximum(np.where(good,uncertainty,1),.05)**2, 0).astype(np.float32)
    return np.where(good[...,None],points,0), weights


def validate_times(times):
    times = np.asarray(times,dtype=np.float64)
    if times.ndim != 1 or not len(times) or not np.isfinite(times).all() or np.any(np.diff(times)<=0):
        raise ValueError('Source timestamps must be finite and strictly increasing')
    return times
