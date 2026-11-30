"""Geometry and handoff checks for the live one-pass ERP projection."""
import unittest
from pathlib import Path
from .test_pipeline import PANORAMICS_ROOT
from smpl_nlf.panoramics import use_checkout
from types import SimpleNamespace

import numpy as np
import torch
from scipy.spatial.transform import Rotation

from smpl_nlf.fused_projection import LivePhysicalSource, draw_compact_overlay, project_physical_erp


class TestFusedProjection(unittest.TestCase):
    @unittest.skipUnless(torch.cuda.is_available(), 'GPU projection requires CUDA')
    @unittest.skipUnless(PANORAMICS_ROOT, 'Set PANORAMICS_ROOT for private projection tests')
    def test_matches_two_pass_projection(self):
        use_checkout(Path(PANORAMICS_ROOT))
        from pano2kinematics.methods.v2.runner import _project_tangent
        from pano2kinematics.methods.v2.so3_geometry import FixedERPRectifier

        height, width = 256, 512
        x = np.broadcast_to(np.arange(width)[None, :], (height, width))
        y = np.broadcast_to(np.arange(height)[:, None], (height, width))
        frame = np.stack(((x * 3 + y) % 256, (x + y * 2) % 256,
                          (x * 2 + y * 3) % 256), axis=-1).astype(np.uint8)
        for angles, view in [((0, 0, 0), (0, 0, 75)),
                             ((18, -12, 7), (35, -20, 95)),
                             ((-30, 15, 12), (-115, 22, 125))]:
            basis = Rotation.from_euler('zyx', angles, degrees=True).as_matrix()
            state = SimpleNamespace(yaw_deg=view[0], pitch_deg=view[1], fov_deg=view[2])
            original = _project_tangent(FixedERPRectifier(width, height, basis).apply(frame),
                                        state, 128, torch, 'cuda:0')
            fused = project_physical_erp(frame, state, 128, basis, 'cuda:0')
            error = (original - fused).abs().mean().item()
            self.assertLess(error, .025, (angles, view, error))
            if angles == (0, 0, 0):
                self.assertLess(error, 1e-5)

    def test_switches_to_physical_frames_only_after_reset(self):
        class Camera:
            def __init__(self):
                self.frames = [np.full((4, 8, 3), n, np.uint8) for n in (1, 2, 3)]
                self.started_at = 1.

            def read(self):
                return True, self.frames.pop(0)

        class Rectified:
            def __init__(self):
                self.source = Camera()
                self.original = None
                self.rectification_s = 1.
                self.misses = 0
                self.idle = None
                self.clock = None

            def read(self):
                ok, self.original = self.source.read()
                return ok, self.original + 10

            def reset_timing(self):
                pass

        source = LivePhysicalSource(Rectified())
        self.assertEqual(source.read()[1][0, 0, 0], 11)
        source.reset_timing()
        self.assertEqual(source.read()[1][0, 0, 0], 2)
        self.assertEqual(source.original[0, 0, 0], 2)
        self.assertEqual(source.rectification_s, 0)

        source.rectified.rectifier = SimpleNamespace(apply=lambda frame: frame + 10)
        def initialize(recovery_source, first_frame):
            self.assertEqual(first_frame[0, 0, 0], 12)
            ok, rectified = recovery_source.read()
            self.assertTrue(ok)
            self.assertEqual(rectified[0, 0, 0], 13)
            return rectified, 'oracle', {'accepted': True}
        raw, oracle, metadata = source.recover(initialize, source.original)
        self.assertEqual(raw[0, 0, 0], 3)
        self.assertEqual(oracle, 'oracle')
        self.assertTrue(metadata['accepted'])
        self.assertTrue(source.physical_tracking)

    def test_compact_overlay_scales_geometry_without_mutating_prediction(self):
        tangent = torch.zeros((1, 3, 1600, 1600))
        prediction = {'joints2d_tangent_px': np.array([[800., 1200.]]),
                      'biomechanics_markers2d_tangent_px': np.array([[160., 320.]])}
        def draw(image, observed, state, metadata, **boxes):
            self.assertEqual(image.shape, (1, 3, 320, 320))
            np.testing.assert_allclose(observed['joints2d_tangent_px'], [[160., 240.]])
            np.testing.assert_allclose(observed['biomechanics_markers2d_tangent_px'], [[32., 64.]])
            np.testing.assert_allclose(boxes['target_box_xywh'], [20., 40., 60., 80.])
            return 'overlay'
        result = draw_compact_overlay(draw, tangent, prediction, None, {},
                                      target_box_xywh=np.array([100., 200., 300., 400.]))
        self.assertEqual(result, 'overlay')
        np.testing.assert_allclose(prediction['joints2d_tangent_px'], [[800., 1200.]])

    @unittest.skipUnless(PANORAMICS_ROOT, 'Set PANORAMICS_ROOT for private projection tests')
    def test_resumed_yolo_recovery_receives_rectified_frame(self):
        use_checkout(Path(PANORAMICS_ROOT))
        from analyses.so3_orientation.so3_adapter import RectifiedSource
        from pano2kinematics.methods.v2 import runner
        from smpl_nlf.async_output import AsyncV2OutputWriter
        from smpl_nlf.live import install_runner

        class Camera:
            is_live = True
            fps = 30.
            metadata = {}
            started_at = 1.
            timestamp_s = 0.
            def read(self):
                return True, np.arange(8 * 4 * 3, dtype=np.uint8).reshape(4, 8, 3)
            def reset_timing(self):
                pass

        raw = Camera().read()[1]
        basis = Rotation.from_euler('z', 20, degrees=True).as_matrix()
        source = RectifiedSource(Camera(), raw, basis)
        original_runner = runner._run_erp_source
        original_yolo = runner.initialize_live_view_from_yolo
        original_writer = runner.V2OutputWriter
        def initialize(recovery_source, frame, **kwargs):
            np.testing.assert_array_equal(frame, source.rectifier.apply(raw))
            return frame, 'oracle', {}
        def run(recovery_source, **kwargs):
            self.assertIs(runner.V2OutputWriter, AsyncV2OutputWriter)
            recovery_source.read()
            recovery_source.reset_timing()
            _, frame = recovery_source.read()
            returned, _, _ = runner.initialize_live_view_from_yolo(recovery_source, frame)
            np.testing.assert_array_equal(returned, raw)
        try:
            runner._run_erp_source = run
            runner.initialize_live_view_from_yolo = initialize
            install_runner(SimpleNamespace())
            runner._run_erp_source(source, prediction_export_transform=SimpleNamespace(basis=basis),
                                   target_lock_class=type('Tracker', (), {}), device='cuda:0')
        finally:
            runner._run_erp_source = original_runner
            runner.initialize_live_view_from_yolo = original_yolo
            self.assertIs(runner.V2OutputWriter, original_writer)


if __name__ == '__main__':
    unittest.main()
