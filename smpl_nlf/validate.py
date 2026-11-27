"""Validate every available SMPL skeleton and summarize measured sequence metrics."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np


def validate(recording,fit,cache,scene,output,render=False):
    import mujoco
    output.mkdir(parents=True,exist_ok=True)
    with np.load(fit/'fit.npz',allow_pickle=False) as archive:d={key:archive[key] for key in archive.files}
    times=d['timestamps'];valid=d['valid'];qpos=np.load(cache/'qpos.npy')
    model=mujoco.MjModel.from_xml_path(str(scene));data=mujoco.MjData(model)
    joints=[mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,'smplh_root' if i==0 else f'smplh_joint_{i}') for i in range(24)]
    bodies=[mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,f'smplh_body_{i}') for i in range(24)]
    errors=[];capsule_errors=[]
    capsules=np.load(cache/'capsules.npz',allow_pickle=False)
    def apply(frame):
        for i,joint in enumerate(joints):
            start=0 if i==0 else 7+4*(i-1);count=7 if i==0 else 4;address=model.jnt_qposadr[joint]
            data.qpos[address:address+count]=qpos[frame,start:start+count]
        mujoco.mj_forward(model,data)
    for frame in np.flatnonzero(valid):
        apply(frame);errors.append(np.linalg.norm(data.xpos[bodies]-d['joints'][frame],axis=-1).max())
        for index,name in enumerate(capsules['region_names']):
            geom=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,'smpl_capsule_'+str(name))
            axis=data.geom_xmat[geom].reshape(3,3)[:,2]*model.geom_size[geom,1]
            endpoints=np.stack((data.geom_xpos[geom]-axis,data.geom_xpos[geom]+axis))
            expected=capsules['endpoints'][frame,index]
            error=min(np.linalg.norm(endpoints-expected,axis=1).max(),np.linalg.norm(endpoints[::-1]-expected,axis=1).max())
            capsule_errors.append(error)
            if error>1e-5:raise ValueError('Portable and simulator capsule geometry disagree')
    if max(errors)>1e-5:raise ValueError(f'Skeleton FK mismatch: {max(errors)}')
    rows=[json.loads(line) for line in (recording/'frames.jsonl').read_text().splitlines()]
    inference=[row['timing'].get('nlf_direct_dense_s',np.nan) for row in rows]
    memory=[row['timing'].get('gpu_max_memory_allocated_bytes',0) or 0 for row in rows]
    manifest=json.loads((recording/'run_manifest.json').read_text())
    dt=np.diff(times);vel=np.diff(d['joints'],axis=0)/dt[:,None,None]
    accel=np.diff(vel,axis=0)/((dt[:-1]+dt[1:])/2)[:,None,None]
    consecutive=valid[2:]&valid[1:-1]&valid[:-2]
    acceleration=np.linalg.norm(accel[consecutive],axis=-1)
    result=dict(frames=len(times),available=int(valid.sum()),duration_s=float(times[-1]-times[0]),
                source_timestamp_basis='PANORAMICS live-source monotonic receive time; not camera exposure time',
                nlf_median_s=float(np.nanmedian(inference)),nlf_p95_s=float(np.nanpercentile(inference,95)),
                nlf_peak_gpu_memory_bytes=int(max(memory)),fitting_peak_gpu_memory_bytes=json.loads((fit/'metadata.json').read_text())['gpu_memory_bytes'],
                fit_median_s=float(np.nanmedian(d['fit_latency_s'])),fit_p95_s=float(np.nanpercentile(d['fit_latency_s'],95)),
                shape_latency_s=float(d['shape_latency_s']),shape_frames=len(d['shape_sample_ids']),
                residual_median_m=float(np.nanmedian(d['residual_m'])),residual_p95_m=float(np.nanpercentile(d['residual_m'],95)),
                unavailable_frequency=float(1-valid.mean()),fk_max_error_m=float(max(errors)),capsule_max_error_m=float(max(capsule_errors)),
                motion_acceleration_median_m_s2=float(np.median(acceleration)),motion_acceleration_p95_m_s2=float(np.percentile(acceleration,95)),
                jitter_interpretation='Acceleration proxy includes real motion and prediction jitter; no ground truth or denoising claim',
                contacts_enabled=False,robot='stationary Kinova; no physical robot connection',placement='configured_not_calibrated',
                source_model=manifest['coordinate_contract']['smpl_output'])
    (output/'sequence-metrics.json').write_text(json.dumps(result,indent=2)+'\n')
    schedule=[(float(times[i]-times[0])+1e-7,i,int(valid[i])) for i in range(len(times))]+[(0.,0,int(valid[0]))]
    (output/'all-frames-schedule.txt').write_text(''.join(f'{time:.17g} {frame} {available}\n' for time,frame,available in schedule))
    if render:
        import cv2
        first=int(np.flatnonzero(valid)[0]);apply(first)
        camera=mujoco.MjvCamera();camera.lookat[:]=[.5,0,1.];camera.distance=3.;camera.azimuth=125;camera.elevation=-15
        model.vis.global_.offwidth=1080;model.vis.global_.offheight=720
        renderer=mujoco.Renderer(model,height=720,width=1080)
        options=mujoco.MjvOption();options.geomgroup[3]=False;options.geomgroup[4]=False
        renderer.update_scene(data,camera=camera,scene_option=options)
        cv2.imwrite(str(output/'replay-first-frame.png'),renderer.render()[:,:,::-1]);renderer.close()
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for key in ('recording','fit','cache','scene','output'):p.add_argument('--'+key,type=Path,required=True)
    p.add_argument('--render',action='store_true');args=p.parse_args()
    result=validate(args.recording,args.fit,args.cache,args.scene,args.output,args.render)
    print(json.dumps({key:value for key,value in result.items() if key!='source_model'},indent=2))

if __name__=='__main__':main()
