"""Fit dense physical-camera observations without any simulator dependencies."""
import argparse
import json
import time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from .observations import sanitize, validate_times
from .placement import resolve_placement


def load_recording(directory, *, landmarks_only=False):
    manifest=json.loads((directory/'run_manifest.json').read_text())
    identity=manifest.get('coordinate_contract',{}).get('smpl_output',{})
    if identity.get('units') != 'm':
        raise ValueError('Dense recording must explicitly declare metre units')
    if (identity.get('joint_ids') != list(range(24))
            or (not landmarks_only and identity.get('vertex_ids') != list(range(6890)))):
        raise ValueError('Recording lacks verified canonical SMPL query identities')
    rows = [json.loads(line) for line in (directory/'frames.jsonl').read_text().splitlines()]
    times = validate_times([row['timestamp_s'] for row in rows])
    vertices = None if landmarks_only else np.full((len(rows),6890,3),np.nan,dtype=np.float32)
    joints = np.full((len(rows),24,3),np.nan,dtype=np.float32)
    vu = None if landmarks_only else np.full((len(rows),6890),np.nan,dtype=np.float32)
    ju = np.full((len(rows),24),np.nan,dtype=np.float32)
    for i,row in enumerate(rows):
        if not row.get('prediction_path') or row.get('smpl_frame_valid') is False: continue
        export = row.get('prediction_export',{})
        if export.get('transform_applied_once') is not True or export.get('metric_points') != 'original_camera_C0_y_down':
            raise ValueError('Requires observations exported exactly once to physical camera C0')
        path = (directory/row['prediction_path']).resolve()
        if not path.is_relative_to(directory.resolve()): raise ValueError('Prediction path escapes recording')
        with np.load(path,allow_pickle=False) as data:
            for target,key,shape in ((vertices,'smpl_vertices_camera_m',(6890,3)),(joints,'smpl_joints_camera_m',(24,3)),
                                     (vu,'smpl_vertices_uncertainty',(6890,)),(ju,'smpl_joints_uncertainty',(24,))):
                if target is None:
                    continue
                if key not in data or data[key].shape != shape:
                    raise ValueError(f'Not a dense SMPL recording: missing/invalid {key}')
                target[i] = data[key]
    return rows,times,vertices,joints,vu,ju


def fit_track(model,fitter,vertices,joints,vu,ju,device='cpu'):
    import torch

    v,vw = sanitize(vertices,vu); j,jw = sanitize(joints,ju)
    valid = (np.count_nonzero(vw,axis=1)>=100) & (np.count_nonzero(jw,axis=1)>=4)
    ids = np.flatnonzero(valid)
    if not len(ids): raise ValueError('No valid dense observations for shared shape estimation')
    sample = ids[np.unique(np.linspace(0,len(ids)-1,min(32,len(ids))).round().astype(int))]
    def tensor(value): return torch.as_tensor(value,dtype=torch.float32,device=device)
    def sync():
        if str(device).startswith('cuda'): torch.cuda.synchronize(device)
    with torch.inference_mode():
        sync(); start=time.perf_counter()
        shared = fitter.fit(tensor(v[sample]),tensor(j[sample]),vertex_weights=tensor(vw[sample]),
                            joint_weights=tensor(jw[sample]),num_iter=3,share_beta=True,scale_fit=False,scale_target=False)
        beta = shared['shape_betas'][:1]
        if not torch.isfinite(beta).all(): raise ValueError('Shared shape estimation failed')
        sync(); shape_time=time.perf_counter()-start
        n=len(v); pose=np.full((n,72),np.nan,np.float32); trans=np.full((n,3),np.nan,np.float32)
        fitted_v=np.full_like(v,np.nan); fitted_j=np.full_like(j,np.nan)
        residual=np.full(n,np.nan); latency=np.full(n,np.nan)
        for i in ids:
            sync(); start=time.perf_counter()
            try:
                result=fitter.fit_with_known_shape(beta,tensor(v[i:i+1]),tensor(j[i:i+1]),
                    vertex_weights=tensor(vw[i:i+1]),joint_weights=tensor(jw[i:i+1]),num_iter=3,scale_fit=False)
                evaluated=model(pose_rotvecs=result['pose_rotvecs'],shape_betas=beta,trans=result['trans'])
                if not all(torch.isfinite(value).all() for value in (result['pose_rotvecs'],result['trans'],evaluated['vertices'],evaluated['joints'])):
                    valid[i]=False; continue
                pose[i]=result['pose_rotvecs'][0].cpu(); trans[i]=result['trans'][0].cpu()
                fitted_v[i]=evaluated['vertices'][0].cpu(); fitted_j[i]=evaluated['joints'][0].cpu()
                squared=((fitted_v[i]-v[i])**2).sum(-1)
                residual[i]=np.sqrt(np.sum(squared*vw[i])/vw[i].sum())
            except (RuntimeError,ValueError):
                valid[i]=False
            finally:
                sync(); latency[i]=time.perf_counter()-start
        rest=model(shape_betas=beta,pose_rotvecs=torch.zeros((1,72),device=device))
    return dict(pose_rotvecs=pose,shape_betas=beta[0].cpu().numpy(),translation_m=trans,
                vertices=fitted_v,joints=fitted_j,valid=valid,residual_m=residual,fit_latency_s=latency,
                rest_vertices=rest['vertices'][0].cpu().numpy(),rest_joints=rest['joints'][0].cpu().numpy(),
                shape_latency_s=np.asarray(shape_time),shape_sample_ids=sample)


def place(result,configuration):
    rotation,shift,target=resolve_placement(configuration)
    valid=result['valid']; ids=np.flatnonzero(valid)
    if not len(ids): raise ValueError('All frame fits failed')
    if shift is None:
        anchor=result['joints'][ids[0],0].copy(); shift=target-rotation@anchor
        status='configured_not_calibrated'
    else:
        status='configured_camera_extrinsic' if 'camera_in_kinova_base' in configuration else 'calibrated_camera_extrinsic'
    # SMPL rotates about its shaped root, not the origin. Transform translation accordingly.
    rest_root=result['rest_joints'][0]
    result['translation_m'][valid]=(result['translation_m'][valid]+rest_root)@rotation.T+shift-rest_root
    roots=Rotation.from_rotvec(result['pose_rotvecs'][valid,:3]).as_matrix()
    result['pose_rotvecs'][valid,:3]=Rotation.from_matrix(rotation@roots).as_rotvec()
    for key in ('vertices','joints'): result[key][valid]=result[key][valid]@rotation.T+shift
    return dict(rotation=rotation.tolist(),translation_m=shift.tolist(),status=status)


def main():
    import torch

    from .embedded import embedded_fitter

    p=argparse.ArgumentParser(description=__doc__)
    for key in ('recording','checkpoint','topology','placement','output'):p.add_argument('--'+key,type=Path,required=True)
    p.add_argument('--device',default='cpu'); args=p.parse_args()
    if args.output.exists():p.error('Output directory must not already exist')
    rows,times,v,j,vu,ju=load_recording(args.recording)
    model,fitter=embedded_fitter(args.checkpoint,args.device,args.topology)
    manifest=json.loads((args.recording/'run_manifest.json').read_text())
    identity=manifest['coordinate_contract']['smpl_output']
    if identity.get('checkpoint_sha256') != model.provenance['checkpoint_sha256']:
        raise ValueError('Recording joint queries and fitting model checkpoints differ')
    result=fit_track(model,fitter,v,j,vu,ju,args.device)
    result['vertex_uncertainty_median']=np.array([np.median(value[np.isfinite(value)]) if np.isfinite(value).any() else np.nan for value in vu])
    result['joint_uncertainty_median']=np.array([np.median(value[np.isfinite(value)]) if np.isfinite(value).any() else np.nan for value in ju])
    placement=place(result,json.loads(args.placement.read_text()))
    args.output.mkdir(parents=True)
    np.savez_compressed(args.output/'fit.npz',**result,timestamps=times,
                        frame_ids=[row['frame_index'] for row in rows],faces=model.faces,
                        weights=model.weights.cpu().numpy(),parents=model.kintree_parents,
                        vertex_uncertainty=vu,joint_uncertainty=ju)
    available=result['valid']; latency=result['fit_latency_s']
    report=dict(format='smpl_fit',format_version=1,coordinate_frame='configured_scene',units='m',
                model=model.provenance,placement=placement,frames=len(rows),available_frames=int(available.sum()),
                unavailable_frequency=float(1-available.mean()),iterations=3,independent_scaling=False,
                shape_latency_s=float(result['shape_latency_s']),
                median_fit_latency_s=float(np.nanmedian(latency)),
                median_residual_m=float(np.nanmedian(result['residual_m'])),
                synthetic=bool(manifest.get('synthetic',False)),
                source_recording=str(args.recording.resolve()),query_identity=identity,
                uncertainty_unit='nlf_score',gpu_memory_bytes=int(torch.cuda.max_memory_allocated(args.device)) if args.device.startswith('cuda') else None)
    (args.output/'metadata.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))

if __name__=='__main__':main()
