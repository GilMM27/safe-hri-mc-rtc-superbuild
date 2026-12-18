import json
import os
import shutil
from pathlib import Path
import subprocess
import tempfile
import time
import unittest
from unittest.mock import Mock, patch
import numpy as np
import torch
from scipy.spatial.transform import Rotation
from smpl_nlf.live import LiveFitter,publish_pose,recovery_tracker,install_resumed_orientation,validate_fit_residual
from .test_pipeline import CHECKPOINT, PANORAMICS_ROOT

FIT = os.environ.get('SMPL_NLF_FIT')
CACHE = os.environ.get('SMPL_NLF_CACHE')

BRIDGE = os.environ.get('SMPL_NLF_BRIDGE_PROBE')
SCENE = os.environ.get('SMPL_NLF_SCENE')


class LiveContracts(unittest.TestCase):
    def test_fit_residual_rejects_bad_fit_before_anchoring_and_accepts_recovery(self):
        class Fitter:
            def fit_with_known_shape(self, *args, **kwargs):
                return {'pose_rotvecs': torch.zeros((1, 72)), 'trans': torch.zeros((1, 3))}
        class Model:
            offset = .2
            def __call__(self, **kwargs):
                return {'vertices': torch.full((1, 6890, 3), self.offset),
                        'joints': torch.zeros((1, 24, 3))}
        live = LiveFitter.__new__(LiveFitter)
        live.device = 'cpu'; live.beta = np.zeros(10, np.float32)
        live.fitter = Fitter(); live.model = Model(); live.max_fit_residual_m = .05
        live.rotation = np.eye(3); live.shift = None; live.target = np.array([1., 0., 1.])
        fields = dict(smpl_vertices_camera_m=np.zeros((6890, 3)),
                      smpl_joints_camera_m=np.zeros((24, 3)),
                      smpl_vertices_uncertainty=np.full(6890, .1),
                      smpl_joints_uncertainty=np.full(24, .1))
        with self.assertRaisesRegex(ValueError, 'Fit residual'):
            live.fit(fields)
        self.assertIsNone(live.shift)
        live.model.offset = .01
        _, _, residual = live.fit(fields)
        self.assertLess(residual, .05)
        np.testing.assert_allclose(live.shift, live.target)

    def test_fit_failure_publishes_invalid_then_recovers(self):
        import threading
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as folder:
            live = LiveFitter.__new__(LiveFitter)
            live.condition = threading.Condition(); live.pending = None; live.stopping = False
            live.metrics = Path(folder) / 'metrics.jsonl'; live.publisher = Mock()
            live.transport_error = None
            live.identity = 'a' * 64; live.session = 1; live.dropped = 0; live.completed = 0
            live.fit = lambda fields: (_ for _ in ()).throw(ValueError('Fit residual exceeds limit')) if fields == 'bad' else (np.zeros(99), np.zeros((6890, 3)), .01)
            published = []
            ready = threading.Event()
            def capture(publisher, identity, session, sequence, source_time, received_at, valid, qpos, vertices):
                published.append((sequence, valid))
                ready.set()
            with patch('smpl_nlf.live.publish_pose', side_effect=capture):
                live.thread = threading.Thread(target=live.run)
                live.thread.start()
                try:
                    for sequence, fields in ((1, 'bad'), (2, 'good')):
                        ready.clear()
                        with live.condition:
                            live.pending = (sequence, float(sequence), time.monotonic(), fields)
                            live.condition.notify()
                        self.assertTrue(ready.wait(2))
                finally:
                    live.close()
            self.assertEqual(published, [(1, False), (2, True)])
            rows = [json.loads(line) for line in live.metrics.read_text().splitlines()]
            self.assertIn('Fit residual', rows[0]['error'])
            self.assertTrue(rows[1]['valid'])

    def test_fit_residual_rejects_invalid_thresholds_and_nonfinite_residual(self):
        for maximum in (0, -1, float('inf'), float('nan')):
            with self.subTest(maximum=maximum), self.assertRaises(ValueError):
                validate_fit_residual(.01, maximum)
        for residual in (float('inf'), float('nan'), .051):
            with self.subTest(residual=residual), self.assertRaises(ValueError):
                validate_fit_residual(residual, .05)
        validate_fit_residual(.05, .05)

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

    @unittest.skipUnless(CHECKPOINT and FIT and CACHE and BRIDGE and SCENE, 'Requires configured SMPL/NLF integration fixtures')
    def test_live_fit_mesh_and_skeleton_use_same_shape_and_placement(self):
        torch.set_num_threads(2)
        with tempfile.TemporaryDirectory() as folder:
            from smpl_nlf.ros_pose import PosePublisher
            from uuid import uuid4
            topic = f'/smpl_nlf/test_{uuid4().hex}/pose'
            cache = Path(folder) / 'cache'
            shutil.copytree(CACHE, cache)
            live=LiveFitter(CHECKPOINT,Path(FIT),cache,dict(R_simulation_from_C0=Rotation.from_euler('x',60,degrees=True).as_matrix().tolist(),initial_torso_position_m=[1,0,1]),topic,Path(folder)/'metrics.jsonl','cpu')
            live.close()
            try:
                model=live.model;beta=torch.tensor(live.beta[None])
                pose=torch.zeros((1,72));pose[0,48]=.4;pose[0,:3]=torch.tensor([.2,.1,-.3])
                with torch.inference_mode():target=model(shape_betas=beta,pose_rotvecs=pose,trans=torch.tensor([[.2,.1,2.]]))
                fields=dict(smpl_vertices_camera_m=target['vertices'][0].numpy(),smpl_joints_camera_m=target['joints'][0].numpy(),smpl_vertices_uncertainty=np.full(6890,.1),smpl_joints_uncertainty=np.full(24,.1))
                qpos,vertices,residual=live.fit(fields)
                np.testing.assert_allclose(qpos[:3],[1,0,1],atol=1e-6)
                quats=qpos[3:].reshape(24,4)[:,[1,2,3,0]]
                pose=Rotation.from_quat(quats).as_rotvec().reshape(1,72)
                with np.load(Path(FIT)/'fit.npz') as data:rest_root=data['rest_joints'][0]
                with torch.inference_mode():result=model(shape_betas=beta,pose_rotvecs=torch.tensor(pose,dtype=torch.float32),trans=torch.tensor((qpos[:3]-rest_root)[None]))
                np.testing.assert_allclose(result['vertices'][0].numpy(),vertices,atol=2e-6)
                self.assertLess(residual,.015)
                publisher = PosePublisher(topic)
                self.addCleanup(publisher.close)
                env=dict(os.environ,SMPLH_CACHE=str(cache),SMPL_NLF_ROS_TOPIC=topic,SMPL_LIVE_TIMEOUT_S='2',SMPL_STATIONARY_ROBOT='1')
                probe=BRIDGE
                with subprocess.Popen([probe,SCENE],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True,env=env) as process:
                    def query():
                        process.stdin.write('update\n');process.stdin.flush();return json.loads(process.stdout.readline())
                    def wait_ready(after_frame=None):
                        deadline=time.monotonic()+1.8;state=query()
                        while (not state['ready'] or (after_frame is not None and state['frame']==after_frame)) and time.monotonic()<deadline:state=query()
                        self.assertTrue(state['ready'])
                        if after_frame is not None:self.assertNotEqual(state['frame'],after_frame)
                        return state
                    initial=query();self.assertFalse(initial['ready']);self.assertEqual(initial['alpha'],0)
                    deadline=time.monotonic()+5
                    while not publisher.publisher.get_subscription_count() and time.monotonic()<deadline:
                        time.sleep(.02)
                    self.assertGreater(publisher.publisher.get_subscription_count(),0)
                    time.sleep(.2)
                    publish_pose(publisher,live.identity,123,1,1,time.monotonic(),True,qpos,vertices)
                    state=wait_ready()
                    np.testing.assert_allclose(state['vertex0'],vertices[0],atol=2e-5)
                    np.testing.assert_allclose(np.array(state['joints']).reshape(24,3),result['joints'][0].numpy(),atol=2e-5)
                    publish_pose(publisher,live.identity,123,2,2,time.monotonic(),False)
                    invalid=query()
                    deadline=time.monotonic()+1
                    while invalid['ready'] and time.monotonic()<deadline:invalid=query()
                    self.assertFalse(invalid['ready']);self.assertAlmostEqual(invalid['alpha'],1,places=5);self.assertTrue(invalid['held'])
                    np.testing.assert_allclose(invalid['joints'],state['joints'],atol=1e-6)
                    moved_qpos=qpos.copy();moved_qpos[0]+=.05;moved_vertices=vertices.copy();moved_vertices[:,0]+=.05
                    publish_pose(publisher,live.identity,123,3,3,time.monotonic(),True,moved_qpos,moved_vertices)
                    recovered=wait_ready(state['frame']);self.assertNotEqual(recovered['frame'],state['frame'])
                    np.testing.assert_allclose(recovered['vertex0'],moved_vertices[0],atol=2e-5)
                    translated_qpos=moved_qpos.copy();translated_qpos[0]+=.05
                    translated_vertices=moved_vertices.copy();translated_vertices[:,0]+=.05
                    publish_pose(publisher,live.identity,123,4,4,time.monotonic(),True,translated_qpos,translated_vertices)
                    moving=wait_ready(recovered['frame'])
                    self.assertTrue(moving['velocity_valid'])
                    self.assertAlmostEqual(moving['velocity_x'],.05,places=4)

                    time.sleep(2.1);expired=query();self.assertFalse(expired['ready']);self.assertAlmostEqual(expired['alpha'],1,places=5);self.assertTrue(expired['held'])
                    self.assertFalse(expired['velocity_valid'])
                    process.stdin.write('quit\n');process.stdin.flush();process.wait(timeout=3)

            finally:del live

if __name__=='__main__':unittest.main()
