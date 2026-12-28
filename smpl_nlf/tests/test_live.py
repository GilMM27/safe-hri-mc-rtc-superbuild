import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch
import numpy as np
import torch
from smpl_nlf.live import LiveLandmarkTracker, recovery_tracker, install_resumed_orientation
from .test_pipeline import PANORAMICS_ROOT


class LiveContracts(unittest.TestCase):
    def test_gap_keeps_last_accepted_fit_as_recovery_seed(self):
        import queue
        import sys
        import time
        from types import SimpleNamespace

        packets = queue.Queue()
        publisher = SimpleNamespace(publish=lambda data: packets.put(json.loads(data)), close=lambda: None)
        first = np.array([1., 0., 0., 0., 0., 0.])
        fitter = Mock(joint_names=[])
        fitter.fit.side_effect = [first, ValueError('Unreliable landmarks'), first.copy()]
        placement = dict(R_simulation_from_C0=np.eye(3).tolist(), t_simulation_from_C0_m=[0, 0, 0])
        prediction = dict(smpl_joints_camera_m=np.zeros((24, 3)), smpl_joints_uncertainty=np.ones(24))

        with (tempfile.TemporaryDirectory() as folder,
              patch('smpl_nlf.landmark_fit.LandmarkFitter', return_value=fitter),
              patch.dict(sys.modules, {'smpl_nlf.ros_pose': SimpleNamespace(PosePublisher=lambda _: publisher)})):
            tracker = LiveLandmarkTracker(None, placement, 'test', Path(folder) / 'fit.jsonl')
            try:
                for index, (frame, valid) in enumerate(((prediction, True), (None, False),
                                                        (prediction, False), (prediction, True))):
                    tracker.submit(frame, np.eye(3), index, time.monotonic())
                    packet = packets.get(timeout=2)
                    self.assertEqual(packet['valid'], valid)
                    self.assertEqual('position' in packet, valid)
                self.assertIs(fitter.fit.call_args.args[-1], first)
            finally:
                tracker.close()

    @unittest.skipUnless(PANORAMICS_ROOT, 'Requires a configured PANORAMICS checkout')
    def test_legacy_live_exports_dense_points_in_physical_camera_frame(self):
        import sys
        from types import SimpleNamespace
        from smpl_nlf import record
        from smpl_nlf.live import install_runner
        from smpl_nlf.panoramics import use_checkout

        root = Path(PANORAMICS_ROOT)
        use_checkout(root)
        from analyses.so3_orientation import async_viewer, so3_adapter
        from pano2kinematics.methods.v2 import panoramics_runtime, runner
        from pano2kinematics.methods.v2.types import ViewState

        points = np.array([[.2, -.3, 1.5]], dtype=np.float32)
        prediction = {'smpl_vertices_camera_m': points}
        state = ViewState(yaw_deg=35, pitch_deg=-12, fov_deg=55)
        submissions = []
        live = SimpleNamespace(submit=lambda *args: submissions.append(args))
        model = SimpleNamespace(J_regressor_post_lbs=torch.zeros(1, 1), provenance={})
        profile = Path(record.__file__).parent / 'camera/panoramics_nlf_s_2560.yaml'
        args = ['record', '--panoramics-root', str(root), '--smpl-checkpoint', 'unused',
                '--smpl-output', '--init-mode', 'legacy', '--live', '--no-rtosim', '--display',
                '--config', str(profile)]

        def process_frame(source, **options):
            self.assertEqual(options['initialization_mode'], 'live_yolo')
            self.assertFalse(options['display'])
            image = np.zeros((2, 4, 3), dtype=np.uint8)
            preview = options['frame_viewer']
            preview(image, image, None, {})
            self.assertIs(preview.viewer.source.original, image)
            preview.close()
            exporter = options['prediction_export_transform']
            options['prediction_output_callback'](prediction=prediction, state_used=state, timestamp_s=.25)
            stored, _ = exporter(prediction, state, 256)
            expected = so3_adapter.D @ so3_adapter.view_rotation_camera_to_erp(state)
            np.testing.assert_allclose(stored['smpl_vertices_camera_m'], points @ expected.T)
            np.testing.assert_allclose(submissions[0][1], expected)
            self.assertEqual(submissions[0][2:], (.25, 42.25))
            return {'status': 'complete'}

        def live_source(**options):
            socket, width, height, fps = (options.pop(key) for key in ('shm_socket','frame_width','frame_height','fps'))
            source = SimpleNamespace(started_at=42., shm_socket=socket,
                                     frame_width=width, frame_height=height, fps=fps)
            return runner._run_erp_source(source, **options)

        with (patch.object(sys, 'argv', args),
              patch.object(record, 'embedded_fitter', return_value=(model, None)),
              patch.object(record, 'sha256', return_value='test-hash'),
              patch.object(so3_adapter, 'POINT_KEYS', so3_adapter.POINT_KEYS),
              patch.dict(panoramics_runtime._RUNTIME_OPTIONS),
              patch.object(panoramics_runtime, 'run_live_erp', panoramics_runtime.run_live_erp),
              patch.object(panoramics_runtime, '_run_live_erp', live_source),
              patch.object(runner, '_run_erp_source', process_frame),
              patch.object(async_viewer, 'AsyncIntegratedViewer') as viewer):
            install_runner(live)
            self.assertEqual(record.main(), 0)
            viewer.assert_called_once()
            viewer.return_value.assert_called_once()
            viewer.return_value.close.assert_called_once()

    @unittest.skipUnless(PANORAMICS_ROOT, 'Requires configured SMPL/NLF integration fixtures')
    def test_resumed_orientation_requires_accepted_gate_and_same_stream(self):
        import sys
        from types import SimpleNamespace
        root=Path(PANORAMICS_ROOT)
        sys.path[:0]=[str(root),str(root/'deps/pano2kinematics')]
        from analyses.so3_orientation import so3_adapter
        original=so3_adapter.run_so3
        try:
            with tempfile.TemporaryDirectory() as folder:
                path=Path(folder)/'manifest.json'
                evidence=dict(nlf_orientation=dict(accepted=False),physical_erp_from_rectified_erp=np.eye(3).tolist())
                manifest=dict(localization_initialization=evidence,source=dict(shm_socket='/tmp/same-camera.sock'))
                path.write_text(json.dumps(manifest))
                with self.assertRaisesRegex(ValueError,'accepted'):install_resumed_orientation(path)
                evidence['nlf_orientation']['accepted']=True;path.write_text(json.dumps(manifest))
                install_resumed_orientation(path)
                with self.assertRaisesRegex(ValueError,'same camera'):
                    so3_adapter.run_so3(dict(erp=dict(shm_socket='/tmp/other.sock')),SimpleNamespace(shm_socket='/tmp/other.sock'),Path(folder))
        finally:so3_adapter.run_so3=original

    def test_sustained_rejection_permits_redetection_without_accepting_pose(self):
        from types import SimpleNamespace
        class Base:
            config=SimpleNamespace(target_recover_bad_frames=12)
            consecutive_rejections=0
            def reject(self,validation,reason=None):
                self.consecutive_rejections+=1;self.state='hold'
                return dict(accepted=False,rejection_phase='hold')
        tracker=recovery_tracker(Base)()
        for _ in range(11):self.assertEqual(tracker.reject({})['rejection_phase'],'hold')
        result=tracker.reject({})
        self.assertEqual(result['rejection_phase'],'active_recover');self.assertFalse(result['accepted'])
