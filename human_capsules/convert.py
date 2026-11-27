"""Offline NLF-S surface correspondences to rigid human capsule regions."""
import argparse, hashlib, json, sys
from pathlib import Path
import numpy as np

def fit(reference, observed, scores):
    valid=np.isfinite(observed).all(1)&np.isfinite(scores)&(scores<=.8)
    x,y=reference[valid],observed[valid]
    if len(x)<3 or np.linalg.matrix_rank(x-x.mean(0),tol=1e-6)<2:raise ValueError('insufficient noncollinear observations')
    weights=1/np.maximum(scores[valid],.05)**2
    for _ in range(4):
        w=weights/weights.sum();cx=(w[:,None]*x).sum(0);cy=(w[:,None]*y).sum(0)
        u,_,vt=np.linalg.svd((x-cx).T@(w[:,None]*(y-cy)))
        rotation=vt.T@np.diag([1,1,np.linalg.det(vt.T@u.T)])@u.T
        shift=cy-rotation@cx
        residual=np.linalg.norm(x@rotation.T+shift-y,axis=1)
        weights=(1/np.maximum(scores[valid],.05)**2)*np.minimum(1,.05/np.maximum(residual,1e-8))
    return rotation,shift,float(np.sqrt(np.mean(residual**2)))

def support_indices(vertices,count=192):
    ids=[int(np.argmax(((vertices-vertices.mean(0))**2).sum(1)))];dist=((vertices-vertices[ids[0]])**2).sum(1)
    while len(ids)<count:
        ids.append(int(np.argmax(dist)));dist=np.minimum(dist,((vertices-vertices[ids[-1]])**2).sum(1))
    return np.array(ids)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run',type=Path,required=True);p.add_argument('--canonical',type=Path,required=True)
    p.add_argument('--model',type=Path,required=True);p.add_argument('--placement',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);p.add_argument('--inflation',type=float,default=0)
    p.add_argument('--panoramics-root',type=Path,required=True)
    args=p.parse_args()
    if args.output.exists():raise ValueError('output must not already exist')
    if not np.isfinite(args.inflation) or args.inflation<0:raise ValueError('inflation must be finite and nonnegative')
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
    from smplh_playback.prepare import REGIONS
    import smplx
    model=smplx.SMPLH(str(args.model),ext=args.model.suffix[1:],use_pca=False,flat_hand_mean=True)
    canonical=np.load(args.canonical)
    if canonical.shape!=tuple(model.v_template.shape) or len(canonical)!=6890:raise ValueError('unsupported canonical/model topology')
    # Exact vertex ordering must be confirmed by matching canonical faces too.
    faces_path=args.canonical.with_name('smpl_faces.npy')
    if faces_path.exists():
        if not np.array_equal(np.load(faces_path),model.faces):raise ValueError('canonical/model faces differ')
    else:
        companion=args.canonical.with_name('smplh.npy')
        if not companion.exists() or not np.array_equal(canonical,np.load(companion)):
            raise ValueError('canonical SMPL/SMPLH identity cannot be verified')
    marker_ids=np.array([4271,4779,1297,3171,3077,3014,5273,4223,5287,5336,4873,4978,4794,5208,5153,5567,5691,5524,5456,3470])
    ids=np.r_[marker_ids,support_indices(canonical)]
    weights=model.lbs_weights.detach().cpu().numpy()
    names=list(REGIONS);labels=np.stack([weights[:,j].sum(1) for j in REGIONS.values()],axis=1).argmax(1)
    reference=[]
    for region in range(len(names)):
        points=canonical[labels==region];center=points.mean(0)
        _,_,v=np.linalg.svd(points-center,full_matrices=False);axis=v[0]
        projection=(points-center)@axis
        a=center+axis*projection.min();b=center+axis*projection.max()
        radius=np.linalg.norm(points-center-np.outer(projection,axis),axis=1).max()+args.inflation
        reference.append((a,b,radius))
    placement=json.loads(args.placement.read_text());rotation=np.asarray(placement['R_simulation_from_C0'],float);target=np.asarray(placement['initial_torso_position_m'],float)
    if rotation.shape!=(3,3) or not np.allclose(rotation.T@rotation,np.eye(3),atol=1e-6) or not np.isclose(np.linalg.det(rotation),1):raise ValueError('invalid placement rotation')
    rows=[json.loads(s) for s in (args.run/'frames.jsonl').read_text().splitlines()]
    endpoints=[];validity=[];residuals=[];times=[];indices=[]
    for row in rows:
        ep=np.full((14,2,3),np.nan);valid=np.zeros(14,bool);error=np.full(14,np.nan)
        if row.get('prediction_path'):
            if not row.get('prediction_export',{}).get('transform_applied_once'):raise ValueError('requires exported C0 observations')
            with np.load(args.run/row['prediction_path']) as data:
                points=np.concatenate([data['biomechanics_markers_camera_m'],data['body_box_support_camera_m']])
                uncertainty=np.concatenate([data['biomechanics_markers_uncertainty'],data['body_box_support_uncertainty']])
            if points.shape!=(212,3):raise ValueError('expected 20 markers and 192 support points')
            for i in range(14):
                selection=labels[ids]==i
                try:
                    r,t,error[i]=fit(canonical[ids[selection]],points[selection],uncertainty[selection])
                    ep[i]=np.stack(reference[i][:2])@r.T+t;valid[i]=error[i]<=.15
                except ValueError:pass
        endpoints.append(ep);validity.append(valid);residuals.append(error);times.append(row['timestamp_s']);indices.append(row['frame_index'])
    endpoints=np.array(endpoints);validity=np.array(validity);times=np.array(times)
    if not np.isfinite(times).all() or np.any(np.diff(times)<=0):raise ValueError('timestamps must increase')
    torso=names.index('torso');first=np.flatnonzero(validity[:,torso])
    if not len(first):raise ValueError('no valid torso for initial placement')
    center=endpoints[first[0],torso].mean(0);endpoints=(endpoints-center)@rotation.T+target
    args.output.mkdir(parents=True)
    np.savez_compressed(args.output/'capsules.npz',timestamps=times,frame_ids=indices,endpoints=endpoints,
        radii=np.array([r[2] for r in reference]),valid=validity,residual_m=residuals,region_names=names)
    report=dict(format_version=1,placement='configured_not_calibrated',canonical_sha256=hashlib.sha256(args.canonical.read_bytes()).hexdigest(),
        query_vertex_ids=ids.tolist(),regions={name:dict(valid_frames=int(validity[:,i].sum()),total_frames=len(times)) for i,name in enumerate(names)},
        source_run=str(args.run.resolve()),note='Template enclosure is not a validated protective envelope')
    (args.output/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report['regions'],indent=2))
if __name__=='__main__':main()
