import json
import os
from pathlib import Path
import tempfile
import unittest
import numpy as np
import torch
from scipy.spatial.transform import Rotation
from smpl_nlf.embedded import embedded_fitter
from smpl_nlf.fit import fit_track,place,load_recording
from smpl_nlf.observations import dense_runtime,sanitize,validate_times
from smpl_nlf.playback import fit_capsule,prepare,source_frame,MAGIC

CHECKPOINT = os.environ.get('NLF_SMPL_CHECKPOINT')
TOPOLOGY = os.environ.get('SMPL_TOPOLOGY')
PANORAMICS_ROOT = os.environ.get('PANORAMICS_ROOT')

class Contracts(unittest.TestCase):
    def test_capsule_fit_resists_outliers_and_offsets_the_axis(self):
        angles = np.linspace(0, 2 * np.pi, 40, endpoint=False)
        rings = np.linspace(-0.25, 0.25, 15)
        points = np.array([[0.1 + 0.04 * np.cos(a), 0.04 * np.sin(a), z]
                           for z in rings for a in angles])
        outliers = [[-0.3, 0.4, 1.2], [0.5, 0.1, -1.]]
        (start, end), radius = fit_capsule(np.vstack((points, outliers)), [0, 0, 1])
        np.testing.assert_allclose([start[:2], end[:2]], [[0.1, 0], [0.1, 0]], atol=0.002)
        self.assertLess(radius, 0.065)
        self.assertLess(end[2] - start[2] + 2 * radius, 0.59)
        gap = points[:, 2] - np.clip(points[:, 2], start[2], end[2])
        radial = points[:, :2] - start[:2]
        distance = np.sqrt(np.sum(radial ** 2, axis=1) + gap ** 2)
        self.assertGreaterEqual(np.mean(distance <= radius + 1e-10), 0.95)

    def test_dense_query_and_preserved_tracking(self):
        class Base:
            vertex_count=0
            def additional_canonical_points(self,root):return (('packed',np.full((212,3),7,np.float32)),)
            def marker_only_prediction_specs(self,groups):return (('markers',20),('support',192))
            def infer(self):
                points=np.arange((212+6890+24)*3).reshape(-1,3)
                return dict(joints_camera_m=points,joints2d_tangent_px=points[:,:2],joint_uncertainty=points[:,0]),{}
        regressor=np.zeros((24,6890),np.float32);regressor[:,0]=1
        runtime=dense_runtime(Base,regressor)()
        with tempfile.TemporaryDirectory() as folder:
            canonical=np.arange(6890*3,dtype=np.float32).reshape(-1,3);root=Path(folder);np.save(root/'smpl.npy',canonical)
            groups=runtime.additional_canonical_points(root)
            self.assertEqual(groups[0][1].shape,(7126,3))
            np.testing.assert_array_equal(groups[0][1][212:7102],canonical)
            np.testing.assert_array_equal(groups[0][1][7102:],regressor@canonical)
            result,_=runtime.infer()
            self.assertEqual(result['joints_camera_m'].shape,(212,3))
            np.testing.assert_array_equal(result['smpl_vertices_camera_m'][0],[636,637,638])
            self.assertEqual(sum(n for _,n in runtime.marker_only_prediction_specs(groups)),7126)
    def test_sanitize_and_gaps(self):
        points=np.array([[1,2,3],[np.nan,2,3],[1,2,3],[1,2,3]])
        cleaned,w=sanitize(points,np.array([.1,.1,np.inf,-1]))
        self.assertTrue(np.isfinite(cleaned).all());self.assertEqual(np.count_nonzero(w),1)
        self.assertEqual(source_frame([10,10.1,10.8],[True,False,True],.5),(1,0,True))
        self.assertEqual(source_frame([10,10.1,10.8],[True,False,True],0),(0,0,False))
        self.assertEqual(source_frame([10,10.1],[False,True],0),(0,None,True))
        for times in ([0,0],[0,np.nan],[]):
            with self.assertRaises(ValueError):validate_times(times)

    def test_recorded_validity_and_sparse_rejection(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder)
            identity=dict(units='m',vertex_ids=list(range(6890)),joint_ids=list(range(24)))
            (root/'run_manifest.json').write_text(json.dumps(dict(coordinate_contract=dict(smpl_output=identity))))
            row=dict(frame_index=0,timestamp_s=7.5,smpl_frame_valid=False,prediction_path='sparse.npz')
            (root/'frames.jsonl').write_text(json.dumps(row)+'\n')
            rows,times,vertices,*_=load_recording(root)
            self.assertEqual(times[0],7.5);self.assertTrue(np.isnan(vertices).all())
            row['smpl_frame_valid']=True
            row['prediction_export']=dict(transform_applied_once=True,metric_points='original_camera_C0_y_down')
            (root/'frames.jsonl').write_text(json.dumps(row)+'\n')
            np.savez(root/'sparse.npz',joints_camera_m=np.zeros((212,3)))
            with self.assertRaisesRegex(ValueError,'Not a dense SMPL recording'):load_recording(root)

    @unittest.skipUnless(PANORAMICS_ROOT, 'Set PANORAMICS_ROOT for private integration tests')
    def test_single_camera_rotation(self):
        import sys
        root=Path(PANORAMICS_ROOT)
        sys.path[:0]=[str(root),str(root/'deps/pano2kinematics')]
        from analyses.so3_orientation import so3_adapter
        original=so3_adapter.POINT_KEYS
        so3_adapter.POINT_KEYS=(*original,'smpl_vertices_camera_m','smpl_joints_camera_m')
        try:
            export=so3_adapter.OriginalCameraExport(np.eye(3))
            rotation=Rotation.from_euler('z',60,degrees=True).as_matrix()
            export.c0_from_cv=lambda state:rotation
            points=np.array([[.1,.2,2]],dtype=np.float32)
            prediction=dict(smpl_vertices_camera_m=points.copy(),smpl_joints_camera_m=points.copy(),smpl_vertices_uncertainty=np.array([.3]))
            result,metadata=export._export(prediction,None,256)
            np.testing.assert_allclose(result['smpl_vertices_camera_m'],points@rotation.T,atol=1e-7)
            np.testing.assert_array_equal(prediction['smpl_vertices_camera_m'],points)
            np.testing.assert_array_equal(result['smpl_vertices_uncertainty'],prediction['smpl_vertices_uncertainty'])
            self.assertTrue(metadata['transform_applied_once'])
        finally:so3_adapter.POINT_KEYS=original

@unittest.skipUnless(CHECKPOINT and TOPOLOGY, 'Set NLF_SMPL_CHECKPOINT and SMPL_TOPOLOGY')
class Reconstruction(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        torch.set_num_threads(2)
        cls.model,cls.fitter=embedded_fitter(CHECKPOINT,topology=TOPOLOGY)

    def test_nonfinite_fit_is_unavailable(self):
        from unittest.mock import patch
        m=self.model;f=self.fitter
        with torch.inference_mode():target=m(pose_rotvecs=torch.zeros((1,72)),shape_betas=torch.zeros((1,10)))
        with patch.object(f,'fit_with_known_shape',return_value=dict(pose_rotvecs=torch.full((1,72),float('nan')),trans=torch.zeros((1,3)))):
            result=fit_track(m,f,target['vertices'].numpy(),target['joints'].numpy(),np.full((1,6890),.1),np.full((1,24),.1))
        self.assertFalse(result['valid'][0]);self.assertTrue(np.isnan(result['vertices']).all())

    def test_fit_fixed_shape_placement_fk_and_cache(self):
        m=self.model;f=self.fitter
        pose=torch.zeros((4,72));pose[0,:3]=torch.tensor([.2,-.1,.3]);pose[1,48]=.45;pose[2,12]=.2
        beta=torch.tensor([[.4,-.3,.2,0,0,0,0,0,0,0]]).expand(4,-1)
        trans=torch.tensor([[.2,.1,2],[.3,.2,2.1],[.1,.1,1.9],[.2,.1,2.]])
        with torch.inference_mode():target=m(pose_rotvecs=pose,shape_betas=beta,trans=trans)
        v=target['vertices'].numpy().copy();j=target['joints'].numpy().copy()
        v[3]=np.nan;j[3]=np.nan
        result=fit_track(m,f,v,j,np.full((4,6890),.1),np.full((4,24),.1))
        np.testing.assert_array_equal(result['valid'],[True,True,True,False])
        self.assertLess(np.nanmax(result['residual_m']),.015)
        rotation=Rotation.from_euler('xyz',[90,0,30],degrees=True).as_matrix()
        place(result,dict(R_simulation_from_C0=rotation,initial_torso_position_m=[1,0,1]))
        with torch.inference_mode():evaluated=m(pose_rotvecs=torch.tensor(result['pose_rotvecs'][:3]),shape_betas=torch.tensor(result['shape_betas'][None]).expand(3,-1),trans=torch.tensor(result['translation_m'][:3]))
        np.testing.assert_allclose(evaluated['vertices'].numpy(),result['vertices'][:3],atol=1e-6)
        with tempfile.TemporaryDirectory() as tmp:
            source=Path(tmp)/'fit';source.mkdir();out=Path(tmp)/'cache'
            np.savez(source/'fit.npz',**result,timestamps=[5,5.04,5.3,5.4],faces=m.faces,weights=m.weights.numpy(),parents=m.kintree_parents)
            prepare(source,out)
            self.assertEqual((out/'smplh_cache.bin').read_bytes()[:8],MAGIC)
            import mujoco
            model=mujoco.MjModel.from_xml_path(str(out/'human.xml'));data=mujoco.MjData(model)
            self.assertEqual(model.nq,99)
            qpos=np.load(out/'qpos.npy')
            capsules=np.load(out/'capsules.npz')
            for frame in range(3):
                for joint in range(24):
                    name='smplh_root' if joint==0 else f'smplh_joint_{joint}'
                    jid=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,name)
                    offset=0 if joint==0 else 7+4*(joint-1)
                    count=7 if joint==0 else 4
                    data.qpos[model.jnt_qposadr[jid]:model.jnt_qposadr[jid]+count]=qpos[frame,offset:offset+count]
                mujoco.mj_forward(model,data)
                for joint in range(24):
                    body=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,f'smplh_body_{joint}')
                    np.testing.assert_allclose(data.xpos[body],result['joints'][frame,joint],atol=2e-6)
                for index,name in enumerate(capsules['region_names']):
                    geom=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,'smpl_capsule_'+str(name))
                    axis=data.geom_xmat[geom].reshape(3,3)[:,2]*model.geom_size[geom,1]
                    endpoints=np.stack((data.geom_xpos[geom]-axis,data.geom_xpos[geom]+axis))
                    expected=capsules['endpoints'][frame,index]
                    error=min(np.linalg.norm(endpoints-expected,axis=1).max(),np.linalg.norm(endpoints[::-1]-expected,axis=1).max())
                    self.assertLess(error,2e-6)
                    self.assertAlmostEqual(model.geom_size[geom,0],float(capsules['radii'][index]),places=6)
            self.assertFalse(model.geom_contype.any());self.assertFalse(model.geom_conaffinity.any())
            np.testing.assert_array_equal(qpos[3],qpos[2])

if __name__=='__main__':unittest.main()
