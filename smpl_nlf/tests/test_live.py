import json
import os
from pathlib import Path
import subprocess
import tempfile
import time
import unittest
from unittest.mock import patch
import numpy as np
import torch
from scipy.spatial.transform import Rotation
from smpl_nlf.live import LiveFitter,write_packet,recovery_tracker,install_resumed_orientation,validate_fit_residual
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
            live.metrics = Path(folder) / 'metrics.jsonl'; live.packet = Path(folder) / 'latest.bin'
            live.identity = 'a' * 64; live.session = 1; live.dropped = 0; live.completed = 0
            live.fit = lambda fields: (_ for _ in ()).throw(ValueError('Fit residual exceeds limit')) if fields == 'bad' else (np.zeros(99), np.zeros((6890, 3)), .01)
            published = []
            ready = threading.Event()
            def capture(path, identity, session, sequence, source_time, received_at, valid, qpos, vertices):
                published.append((sequence, valid))
                ready.set()
            with patch('smpl_nlf.live.write_packet', side_effect=capture):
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

    @unittest.skipUnless(BRIDGE and SCENE and CACHE, 'Requires configured SMPL/NLF integration fixtures')
    def test_explicit_mesh_geometry_survives_smpl_initialization(self):
        with tempfile.TemporaryDirectory() as folder:
            env=dict(os.environ,SMPLH_CACHE=str(CACHE),SMPL_LIVE_PATH=str(Path(folder)/'absent.bin'),
                     SMPLH_CONTACT_MODE='off',SMPLH_ROBOT_GROUP='3',SMPLH_DISTANCE_MODE='sch_approx',
                     SMPL_DISTANCE_GEOMETRY='collision')
            probe=BRIDGE
            scene=SCENE
            with subprocess.Popen([probe,scene,'mesh'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True,env=env) as process:
                process.stdin.write('update\n');process.stdin.flush()
                state=json.loads(process.stdout.readline())
                self.assertEqual(state['distance_geometry'],'mesh')
                process.stdin.write('quit\n');process.stdin.flush();process.wait(timeout=3)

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
            live=LiveFitter(CHECKPOINT,Path(FIT),Path(CACHE),dict(R_simulation_from_C0=Rotation.from_euler('x',60,degrees=True).as_matrix().tolist(),initial_torso_position_m=[1,0,1]),Path(folder)/'live.bin','cpu')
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
                hold_control=os.environ.get('SMPL_LIVE_HOLD_FOR_CONTROL')=='1'
                packet=Path(folder)/'bridge.bin'
                env=dict(os.environ,SMPLH_CACHE=str(CACHE),SMPL_LIVE_PATH=str(packet),SMPL_LIVE_TIMEOUT_S='2',SMPLH_ROBOT_GROUP='3',SMPLH_DISTANCE_EVERY='1',SMPLH_DISTANCE_MODE='sch_approx',SMPL_STATIONARY_ROBOT='1')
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
                    write_packet(packet,live.identity,123,1,1,time.monotonic(),True,qpos,vertices)
                    state=wait_ready()
                    np.testing.assert_allclose(state['vertex0'],vertices[0],atol=2e-5)
                    np.testing.assert_allclose(np.array(state['joints']).reshape(24,3),result['joints'][0].numpy(),atol=2e-5)
                    write_packet(packet,live.identity,123,2,2,time.monotonic(),False)
                    invalid=query();self.assertEqual(invalid['ready'],hold_control);self.assertAlmostEqual(invalid['alpha'],1,places=5);self.assertTrue(invalid['held']);self.assertTrue(invalid['geometry_ready'])
                    np.testing.assert_allclose(invalid['joints'],state['joints'],atol=1e-6)
                    moved_qpos=qpos.copy();moved_qpos[0]+=.05;moved_vertices=vertices.copy();moved_vertices[:,0]+=.05
                    write_packet(packet,live.identity,123,3,3,time.monotonic(),True,moved_qpos,moved_vertices)
                    recovered=wait_ready(state['frame']);self.assertNotEqual(recovered['frame'],state['frame'])
                    np.testing.assert_allclose(recovered['vertex0'],moved_vertices[0],atol=2e-5)
                    self.assertEqual(recovered['velocity_valid_pairs'],98 if hold_control else 0)
                    translated_qpos=moved_qpos.copy();translated_qpos[0]+=.05
                    translated_vertices=moved_vertices.copy();translated_vertices[:,0]+=.05
                    write_packet(packet,live.identity,123,4,4,time.monotonic(),True,translated_qpos,translated_vertices)
                    moving=wait_ready(recovered['frame'])
                    self.assertEqual(moving['velocity_valid_pairs'],98)
                    self.assertAlmostEqual(moving['velocity_x'],.05,places=4)

                    time.sleep(2.1);expired=query();self.assertEqual(expired['ready'],hold_control);self.assertAlmostEqual(expired['alpha'],1,places=5);self.assertTrue(expired['held']);self.assertTrue(expired['geometry_ready'])
                    if hold_control:
                        self.assertGreater(expired['distance_sequence'],moving['distance_sequence'])
                        self.assertEqual(expired['velocity_valid_pairs'],98)
                        self.assertAlmostEqual(expired['velocity_x'],0,places=6)
                    process.stdin.write('quit\n');process.stdin.flush();process.wait(timeout=3)

                # Keep the old completed distance query while the new mesh is
                # waiting for the asynchronous worker's next submission.
                handoff_packet=Path(folder)/'handoff.bin'
                handoff_env=dict(env,SMPL_LIVE_PATH=str(handoff_packet),SMPL_LIVE_TIMEOUT_S='10',
                                 SMPL_LIVE_HOLD_FOR_CONTROL='1',SMPLH_DISTANCE_EVERY='1000')
                with subprocess.Popen([probe,SCENE],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True,env=handoff_env) as process:
                    def handoff_query():
                        process.stdin.write('update\n');process.stdin.flush();return json.loads(process.stdout.readline())
                    handoff_query()
                    write_packet(handoff_packet,live.identity,456,1,1,time.monotonic(),True,qpos,vertices)
                    deadline=time.monotonic()+1.8
                    first=handoff_query()
                    while not first['ready'] and time.monotonic()<deadline:first=handoff_query()
                    self.assertTrue(first['ready'])
                    write_packet(handoff_packet,live.identity,456,2,2,time.monotonic(),True,moved_qpos,moved_vertices)
                    pending=handoff_query()
                    self.assertTrue(pending['ready'])
                    self.assertEqual(pending['frame'],first['frame'])
                    self.assertTrue(pending['geometry_ready'])
                    self.assertEqual(pending['velocity_valid_pairs'],98)
                    self.assertAlmostEqual(pending['velocity_x'],0,places=6)
                    process.stdin.write('advance\n');process.stdin.flush()
                    stale=json.loads(process.stdout.readline())
                    self.assertGreater(stale['distance_age_s'],.25)
                    self.assertFalse(stale['geometry_ready'])
                    process.stdin.write('quit\n');process.stdin.flush();process.wait(timeout=3)

                mesh_packet=Path(folder)/'mesh.bin'
                # Approximate mesh patch queries can exceed the earlier 2 s
                # packet timeout on a busy CPU; keep this geometry check fresh.
                mesh_env=dict(env,SMPL_LIVE_PATH=str(mesh_packet),SMPL_DISTANCE_GEOMETRY='collision',
                              SMPL_LIVE_TIMEOUT_S='10')
                with subprocess.Popen([probe,SCENE,'mesh'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True,env=mesh_env) as process:
                    def mesh_query():
                        process.stdin.write('update\n');process.stdin.flush();return json.loads(process.stdout.readline())
                    mesh_query()
                    write_packet(mesh_packet,live.identity,789,1,1,time.monotonic(),True,qpos,vertices)
                    deadline=time.monotonic()+5
                    mesh_state=mesh_query()
                    while not mesh_state['ready'] and time.monotonic()<deadline:mesh_state=mesh_query()
                    self.assertTrue(mesh_state['ready'])
                    self.assertEqual(mesh_state['distance_geometry'],'mesh')
                    self.assertGreater(mesh_state['distance_total_pairs'],state['distance_total_pairs'])
                    process.stdin.write('quit\n');process.stdin.flush();process.wait(timeout=3)

            finally:del live

if __name__=='__main__':unittest.main()
