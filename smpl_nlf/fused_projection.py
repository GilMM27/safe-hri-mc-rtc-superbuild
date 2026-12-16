"""Sample live tracking tangents directly from the physical ERP camera frame."""
from functools import lru_cache
import math

import cv2
import numpy as np
import torch
import torch.nn.functional as functional


@lru_cache(maxsize=8)
def _tangent_pixels(size, device):
    coords = torch.arange(size, dtype=torch.float32, device=device) - size / 2
    y, x = torch.meshgrid(coords, coords, indexing='ij')
    return x, y


def project_physical_erp(frame_bgr, state, size, physical_from_virtual, device):
    """One bilinear sample: tangent ray -> rectified ERP -> physical ERP."""
    from pano2kinematics.methods.v2.target_locked.geometry import view_rotation_camera_to_erp

    height, width = frame_bgr.shape[:2]
    if width != 2 * height:
        raise ValueError('Expected a 2:1 physical ERP')
    size = int(size)
    x, y = _tangent_pixels(size, str(device))
    focal = size / (2 * math.tan(math.radians(float(state.fov_deg)) / 2))
    rays = torch.stack((x / focal, y / focal, torch.ones_like(x)), dim=-1)
    rotation = physical_from_virtual @ view_rotation_camera_to_erp(state)
    matrix = torch.as_tensor(rotation.T.copy(), dtype=torch.float32, device=device)
    physical = rays @ matrix
    longitude = torch.atan2(physical[..., 0], physical[..., 2])
    latitude = torch.atan2(physical[..., 1], torch.linalg.vector_norm(physical[..., (0, 2)], dim=-1))
    # Equilib's current tangent projector adds +0.5 when converting rays to
    # ERP samples. Preserve that offset so changing to one pass does not move
    # NLF's target crop by a source pixel.
    pixel_x = (longitude / (2 * math.pi) + .5) * width + .5
    pixel_y = (.5 - latitude / math.pi) * height + .5

    # The two padded columns make the physical ERP seam truly periodic.
    padded_x = torch.remainder(pixel_x + .5, width) + .5
    pixel_y = pixel_y.clamp(0, height - 1)
    grid = torch.stack((2 * padded_x / (width + 1) - 1,
                        2 * pixel_y / (height - 1) - 1), dim=-1)[None]
    rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
    image = torch.from_numpy(np.ascontiguousarray(rgb)).to(device, non_blocking=True)
    image = image.permute(2, 0, 1).float().div_(255).unsqueeze(0)
    image = torch.cat((image[..., -1:], image, image[..., :1]), dim=-1)
    with torch.inference_mode():
        return functional.grid_sample(image, grid, mode='bilinear',
                                      padding_mode='border', align_corners=True)


class LivePhysicalSource:
    """Preserve rectified bootstrap frames; deliver raw frames during tracking."""
    def __init__(self, rectified):
        self.rectified = rectified
        self.physical_tracking = False

    def __getattr__(self, key):
        return getattr(self.rectified, key)

    def reset_timing(self):
        self.rectified.reset_timing()
        self.physical_tracking = True

    def read(self):
        if not self.physical_tracking:
            return self.rectified.read()
        ok, frame = self.rectified.source.read()
        if ok and frame is not None:
            clock = self.rectified.clock
            if clock is not None and clock.first_runtime_frame_s is None:
                import time
                clock.first_runtime_frame_s = time.perf_counter()
                clock.first_runtime_frame_origin = 'live_source'
            self.rectified.original = frame
            self.rectified.frame_origin = 'live_source'
            self.rectified.rectification_s = 0.
            self.rectified.misses = 0
            return True, frame
        self.rectified.misses += 1
        if self.rectified.idle is not None and not self.rectified.idle(self.rectified.misses):
            raise KeyboardInterrupt('viewer quit while waiting for live frames')
        return False, None

    def recover(self, initializer, frame, **options):
        self.physical_tracking = False
        try:
            rectified = self.rectified.rectifier.apply(frame)
            _, oracle, metadata = initializer(self, rectified, **options)
            # The initializer may have consumed newer frames. Return the matching
            # physical frame for the fused runtime projection.
            return self.rectified.original, oracle, metadata
        finally:
            self.physical_tracking = True


class ReducedRectifiedViewer:
    """Rectify only the small viewer thumbnail, leaving inference at full quality."""
    def __init__(self, viewer, physical_from_virtual):
        from pano2kinematics.methods.v2.so3_geometry import FixedERPRectifier
        self.viewer = viewer
        self.rectifier = FixedERPRectifier(320, 160, physical_from_virtual)

    def __getattr__(self, key):
        return getattr(self.viewer, key)

    def __call__(self, frame, tangent, prediction, metadata):
        thumbnail = self.rectifier.apply(cv2.resize(frame, (320, 160)))
        return self.viewer(thumbnail, tangent, prediction, metadata)


def draw_compact_overlay(original, tangent, prediction, state, metadata,
                         target_box_xywh=None, expected_target_box_xywh=None,
                         target_lock_metadata=None):
    """Draw the viewer's 320px tangent without a full-size GPU download."""
    size = int(tangent.shape[-1])
    display_size = min(size, 320)
    if size == display_size:
        return original(tangent, prediction, state, metadata,
                        target_box_xywh=target_box_xywh,
                        expected_target_box_xywh=expected_target_box_xywh,
                        target_lock_metadata=target_lock_metadata)
    scale = display_size / size
    reduced = functional.interpolate(tangent, size=(display_size, display_size),
                                     mode='bilinear', align_corners=False)
    if prediction is not None:
        prediction = dict(prediction)
        for key in ('joints2d_tangent_px', 'biomechanics_markers2d_tangent_px'):
            if key in prediction:
                prediction[key] = np.asarray(prediction[key]) * scale
    target_box = None if target_box_xywh is None else np.asarray(target_box_xywh) * scale
    expected_box = (None if expected_target_box_xywh is None else
                    np.asarray(expected_target_box_xywh) * scale)
    return original(reduced, prediction, state, metadata,
                    target_box_xywh=target_box,
                    expected_target_box_xywh=expected_box,
                    target_lock_metadata=target_lock_metadata)
