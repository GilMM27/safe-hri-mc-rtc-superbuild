import json
import os
from pathlib import Path
import subprocess
import tempfile
import time
import unittest
import numpy as np
import torch
from scipy.spatial.transform import Rotation
from .live import LiveFitter,write_packet,HEADER,recovery_tracker,install_resumed_orientation
from .test_pipeline import CHECKPOINT

PROBE=Path('/home/gilberto/workspace/build/smpl-native/smpl_live_input_probe')
FIT=Path('/home/gilberto/workspace/safe-rl-qp-mc-rtc-superbuild/datasets/panoramics-smpl/validation/camera-fit')
CACHE=Path('/home/gilberto/workspace/safe-rl-qp-mc-rtc-superbuild/datasets/panoramics-smpl/validation/camera-cache')

class LiveContracts(unittest.TestCase):
    def test_resumed_orientation_requires_accepted_gate_and_same_stream(self):
        import sys
        from types import SimpleNamespace
        root=Path(CHECKPOINT).parents[3]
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

    def test_atomic_transport_expiry_invalidity_and_identity(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);identity='a'*64;(root/'live_identity.txt').write_text(identity)
            packet=root/'latest.bin';env=dict(os.environ,SMPL_LIVE_PATH=str(packet),SMPL_LIVE_TIMEOUT_S='.1')
            with subprocess.Popen([str(PROBE),str(root/'smplh_cache.bin')],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True,env=env) as process:
                def poll():
                    process.stdin.write('poll\n');process.stdin.flush();return json.loads(process.stdout.readline())
                self.assertFalse(poll()['fresh'])
                qpos=np.r_[np.array([1,0,1]),np.tile([1,0,0,0],24)].astype(np.float32)
                vertices=np.zeros((6890,3),np.float32)
                def send(sequence,valid=True,session=12,identity=identity):
                    write_packet(packet,identity,session,sequence,float(sequence),time.monotonic(),valid,qpos,vertices)
                send(1);state=poll();self.assertTrue(state['fresh']);self.assertEqual(state['root_x'],1)
                time.sleep(.12);self.assertFalse(poll()['fresh'])
                send(2,False);state=poll();self.assertFalse(state['fresh']);self.assertTrue(state['have_pose']);self.assertEqual(state['root_x'],1)
                send(3);self.assertTrue(poll()['fresh'])
                send(4,identity='b'*64);state=poll();self.assertEqual(state['sequence'],3);self.assertGreater(state['rejected'],0)
                send(2);self.assertEqual(poll()['sequence'],3)
                send(1,False,session=13);state=poll();self.assertFalse(state['fresh']);self.assertTrue(state['have_pose']);self.assertEqual(state['root_x'],1)
                send(2,session=13);state=poll();self.assertEqual(state['sequence'],2);self.assertTrue(state['fresh'])
                self.assertEqual(packet.stat().st_size,HEADER.size+(99+6890*3)*4)
                process.stdin.write('quit\n');process.stdin.flush();process.wait(timeout=3)

    def test_live_fit_mesh_and_skeleton_use_same_shape_and_placement(self):
        torch.set_num_threads(2)
        with tempfile.TemporaryDirectory() as folder:
            live=LiveFitter(CHECKPOINT,FIT,CACHE,dict(R_simulation_from_C0=Rotation.from_euler('x',60,degrees=True).as_matrix().tolist(),initial_torso_position_m=[1,0,1]),Path(folder)/'live.bin','cpu')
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
                with np.load(FIT/'fit.npz') as data:rest_root=data['rest_joints'][0]
                with torch.inference_mode():result=model(shape_betas=beta,pose_rotvecs=torch.tensor(pose,dtype=torch.float32),trans=torch.tensor((qpos[:3]-rest_root)[None]))
                np.testing.assert_allclose(result['vertices'][0].numpy(),vertices,atol=2e-6)
                self.assertLess(residual,.015)
                hold_control=os.environ.get('SMPL_LIVE_HOLD_FOR_CONTROL')=='1'
                packet=Path(folder)/'bridge.bin'
                env=dict(os.environ,SMPLH_CACHE=str(CACHE),SMPL_LIVE_PATH=str(packet),SMPL_LIVE_TIMEOUT_S='2',SMPLH_ROBOT_GROUP='3',SMPLH_DISTANCE_EVERY='1',SMPLH_DISTANCE_MODE='sch_approx',SMPL_STATIONARY_ROBOT='1')
                probe='/home/gilberto/workspace/build/smpl-native/smpl_live_bridge_probe'
                with subprocess.Popen([probe,'/home/gilberto/workspace/safe-rl-qp-mc-rtc-superbuild/datasets/panoramics-smpl/live/scene.xml'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True,env=env) as process:
                    def query():
                        process.stdin.write('update\n');process.stdin.flush();return json.loads(process.stdout.readline())
                    def wait_ready():
                        deadline=time.monotonic()+1.8;state=query()
                        while not state['ready'] and time.monotonic()<deadline:state=query()
                        self.assertTrue(state['ready']);return state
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
                    recovered=wait_ready();self.assertNotEqual(recovered['frame'],state['frame'])
                    np.testing.assert_allclose(recovered['vertex0'],moved_vertices[0],atol=2e-5)
                    self.assertEqual(recovered['velocity_valid_pairs'],98 if hold_control else 0)
                    translated_qpos=moved_qpos.copy();translated_qpos[0]+=.05
                    translated_vertices=moved_vertices.copy();translated_vertices[:,0]+=.05
                    write_packet(packet,live.identity,123,4,4,time.monotonic(),True,translated_qpos,translated_vertices)
                    moving=wait_ready()
                    self.assertEqual(moving['velocity_valid_pairs'],98)
                    self.assertAlmostEqual(moving['velocity_x'],.05,places=4)

                    time.sleep(2.1);expired=query();self.assertEqual(expired['ready'],hold_control);self.assertAlmostEqual(expired['alpha'],1,places=5);self.assertTrue(expired['held']);self.assertTrue(expired['geometry_ready'])
                    if hold_control:
                        self.assertEqual(expired['velocity_valid_pairs'],98)
                        self.assertAlmostEqual(expired['velocity_x'],0,places=6)
                    process.stdin.write('quit\n');process.stdin.flush();process.wait(timeout=3)

            finally:del live

if __name__=='__main__':unittest.main()
