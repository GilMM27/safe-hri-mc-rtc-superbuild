"""Create explicitly synthetic dense observations for reproducible smoke tests."""
import argparse
import json
from pathlib import Path
import numpy as np
import torch
from .embedded import embedded_fitter


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--checkpoint',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    args=p.parse_args()
    if args.output.exists():p.error('Output must not exist')
    torch.set_num_threads(2);model,_=embedded_fitter(args.checkpoint)
    n=12;pose=torch.zeros((n,72));pose[:,:3]=torch.tensor([.2,-.1,.3]);pose[:,48]=torch.linspace(0,.5,n)
    beta=torch.tensor([[.4,-.3,.2,0,0,0,0,0,0,0]]).expand(n,-1)
    trans=torch.tensor([[.2,.1,2.]]).expand(n,-1)
    with torch.inference_mode():target=model(pose_rotvecs=pose,shape_betas=beta,trans=trans)
    args.output.mkdir(parents=True);(args.output/'predictions').mkdir()
    rows=[]
    for i in range(n):
        row=dict(frame_index=i,timestamp_s=100+i*.05+(0 if i<6 else .2),synthetic=True)
        if i not in (4,5):
            name=f'predictions/{i:04d}.npz';row['prediction_path']=name
            row['prediction_export']=dict(transform_applied_once=True,metric_points='original_camera_C0_y_down')
            np.savez(args.output/name,smpl_vertices_camera_m=target['vertices'][i].numpy(),smpl_joints_camera_m=target['joints'][i].numpy(),
                     smpl_vertices_uncertainty=np.full(6890,.1,np.float32),smpl_joints_uncertainty=np.full(24,.1,np.float32))
        rows.append(row)
    (args.output/'frames.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in rows))
    (args.output/'run_manifest.json').write_text(json.dumps(dict(synthetic=True,note='No camera capture; not end-to-end completion evidence',model=model.provenance,coordinate_contract=dict(smpl_output=dict(model.provenance,vertex_ids=list(range(6890)),joint_ids=list(range(24))))),indent=2)+'\n')

if __name__=='__main__':main()
