"""Bake fitted SMPL into a versioned 24-joint, timestamped playback cache."""
import argparse
import json
import struct
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from .observations import validate_times
from smplh_playback.prepare import segment
from smplh_playback.contact_proxies import SEGMENTS, capsule_axis

MAGIC=b'SMPLC2\0\0'
CAPSULE_FIT_VERSION = 2
REGIONS={
    'head':[15], 'torso':[0,3,6,9,12,13,14],
    'left_upper_arm':[16], 'left_forearm':[18], 'left_hand':[20,22],
    'right_upper_arm':[17], 'right_forearm':[19], 'right_hand':[21,23],
    'left_thigh':[1], 'left_lower_leg':[4], 'left_foot':[7,10],
    'right_thigh':[2], 'right_lower_leg':[5], 'right_foot':[8,11]}


def source_frame(times,valid,elapsed):
    """Return observation index, held pose index, and stale flag; no future pose."""
    times=validate_times(times); valid=np.asarray(valid,dtype=bool)
    if valid.shape!=times.shape or not np.isfinite(elapsed) or elapsed<0:raise ValueError('Invalid playback inputs')
    index=min(int(np.searchsorted(times,times[0]+elapsed,side='right')-1),len(times)-1)
    available=np.flatnonzero(valid[:index+1])
    return index,(int(available[-1]) if len(available) else None),not bool(valid[index])


def fit_capsule(points, axis=None):
    """Fit a compact capsule to at least 95% of the region's rest vertices."""
    points = np.asarray(points, dtype=np.float64)
    if not len(points) or not np.isfinite(points).all():
        raise ValueError("Capsule fitting requires finite region vertices")
    if axis is None:
        center = np.median(points, axis=0)
        distance = np.linalg.norm(points - center, axis=1)
        axis = capsule_axis(points[distance <= np.quantile(distance, 0.95)])
    axis = np.asarray(axis, dtype=np.float64)
    norm = np.linalg.norm(axis)
    if not np.isfinite(norm) or norm < 1e-10:
        raise ValueError("Capsule fitting requires a nonzero axis")
    axis = axis / norm

    along = points @ axis
    transverse = points - along[:, None] * axis
    offset = np.median(transverse, axis=0)
    offset -= (offset @ axis) * axis
    radial_squared = np.sum((transverse - offset) ** 2, axis=1)
    lower, upper = np.quantile(along, [0.025, 0.975])
    middle = (lower + upper) / 2

    # Fit the radius to distance from a finite segment, including the rounded ends.
    # Select the smallest-volume candidate at the same vertex coverage.
    best = None
    best_volume = np.inf
    coverage_index = int(np.ceil(0.95 * len(points))) - 1
    for lower_endpoint in np.linspace(lower, middle, 13):
        for upper_endpoint in np.linspace(middle, upper, 13):
            start, stop = lower_endpoint, upper_endpoint
            # MuJoCo's fromto representation needs a nonzero segment, even for a sphere-like fit.
            if stop - start < 0.002:
                start, stop = middle - 0.001, middle + 0.001
            axial_gap = along - np.clip(along, start, stop)
            distance_squared = radial_squared + axial_gap ** 2
            radius = max(0.015, float(np.sqrt(np.partition(distance_squared, coverage_index)[coverage_index])))
            volume = radius ** 2 * (stop - start + 4 * radius / 3)
            if volume < best_volume:
                best_volume = volume
                best = np.stack((offset + start * axis, offset + stop * axis)), radius
    return best


def prepare(source,output):
    if output.exists():raise ValueError('Output directory must not already exist')
    with np.load(source/'fit.npz',allow_pickle=False) as data: d={key:data[key] for key in data.files}
    times=validate_times(d['timestamps']);valid=d['valid'].astype(bool)
    if valid.shape!=times.shape or not valid.any():raise ValueError('No available fits')
    n=len(times); v=d['vertices'];j=d['joints']; faces=d['faces']; weights=d['weights']
    if v.shape!=(n,6890,3) or j.shape!=(n,24,3) or d['pose_rotvecs'].shape!=(n,72):raise ValueError('Invalid SMPL fit dimensions')
    if not np.isfinite(v[valid]).all() or not np.isfinite(j[valid]).all() or not np.isfinite(d['pose_rotvecs'][valid]).all():raise ValueError('Nonfinite available fit')
    qpos=np.full((n,99),np.nan,dtype=np.float32)
    qpos[valid,:3]=j[valid,0]
    quat=Rotation.from_rotvec(d['pose_rotvecs'][valid].reshape(-1,3)).as_quat()[:,[3,0,1,2]]
    qpos[valid,3:]=quat.reshape(-1,96)
    # Unavailable frames store the last available pose; validity remains authoritative.
    first=int(np.flatnonzero(valid)[0]); held=first
    v=v.copy()
    for i in range(n):
        if valid[i]:held=i
        else:qpos[i]=qpos[held];v[i]=v[held]
    regions=segment(weights,faces,REGIONS)
    output.mkdir(parents=True)
    for name,value in dict(qpos=qpos,vertices=v,faces=faces,timestamps=times,valid=valid,joints=j).items():np.save(output/(name+'.npy'),value)
    np.savez(output/'regions.npz',**regions)
    with (output/'smplh_cache.bin').open('wb') as stream:
        stream.write(struct.pack('<8sIIIIId',MAGIC,n,6890,len(faces),len(regions),99,1.0))
        for name,ids in regions.items():
            encoded=name.encode();stream.write(encoded+bytes(64-len(encoded)))
            stream.write(struct.pack('<I',len(ids)));stream.write(np.asarray(ids,dtype='<u4').tobytes())
        stream.write(np.asarray(times,dtype='<f8').tobytes())
        stream.write(valid.astype('u1').tobytes());stream.write(bytes((-n)%4))
        stream.write(np.asarray(qpos,dtype='<f4').tobytes());stream.write(np.asarray(v,dtype='<f4').tobytes())
        stream.write(np.asarray(faces,dtype='<u4').tobytes())
    root=ET.Element('mujoco',model='smpl');ET.SubElement(root,'compiler',angle='radian')
    asset=ET.SubElement(root,'asset');ET.SubElement(asset,'mesh',name='smplh_surface',file="surface.obj")
    with (output/'surface.obj').open('w') as stream:
        for point in v[first]:stream.write('v '+' '.join(map(str,point))+'\n')
        for point in v[first]:stream.write('vn 0 0 1\n')
        for face in faces:stream.write('f '+' '.join(f'{i}//{i}' for i in face+1)+'\n')
    world=ET.SubElement(root,'worldbody');visual=ET.SubElement(world,'body',name='smplh_visual')
    ET.SubElement(visual,'geom',name='smplh_surface',type='mesh',mesh='smplh_surface',contype='0',conaffinity='0',group='2',rgba='.65 .75 .85 1')
    rest=d['rest_joints'];bodies=[]
    for i,parent_id in enumerate(d['parents']):
        parent=world if i==0 else bodies[int(parent_id)]
        offset=np.zeros(3) if i==0 else rest[i]-rest[int(parent_id)]
        body=ET.SubElement(parent,'body',name=f'smplh_body_{i}',pos=' '.join(map(str,offset)))
        if i==0:ET.SubElement(body,'freejoint',name='smplh_root')
        else:ET.SubElement(body,'joint',name=f'smplh_joint_{i}',type='ball')
        ET.SubElement(body,'inertial',pos='0 0 0',mass='.01',diaginertia='.0001 .0001 .0001')
        ET.SubElement(body,'geom',type='sphere',size='.025',contype='0',conaffinity='0',group='3',rgba='.9 .5 .2 .3')
        bodies.append(body)
    scores=np.stack([weights[:,ids].sum(1) for ids in REGIONS.values()],axis=1)
    labels=scores.argmax(1);names=list(REGIONS)
    capsule_local=[];capsule_radii=[];capsule_joints=[]
    for name,joint,end in SEGMENTS:
        points=d['rest_vertices'][labels==names.index(name)]-rest[joint]
        axis = rest[end] - rest[joint] if end is not None else None
        endpoints, radius = fit_capsule(points, axis)
        capsule_local.append(endpoints)
        capsule_radii.append(radius)
        capsule_joints.append(joint)
        ET.SubElement(bodies[joint],'geom',name='smpl_capsule_'+name,type='capsule',
                      size=str(radius),fromto=' '.join(map(str,endpoints.ravel())),contype='0',conaffinity='0',group='4',rgba='.9 .4 .1 .35')
    # Portable posed geometry for simulator-free distance providers.
    endpoints=np.full((n,len(SEGMENTS),2,3),np.nan,np.float32)
    relative=Rotation.from_rotvec(d['pose_rotvecs'][valid].reshape(-1,3)).as_matrix().reshape(-1,24,3,3)
    global_rotations=relative.copy()
    for joint in range(1,24):global_rotations[:,joint]=global_rotations[:,int(d['parents'][joint])]@relative[:,joint]
    for index,joint in enumerate(capsule_joints):
        endpoints[valid,index]=np.asarray(capsule_local[index])[None]@global_rotations[:,joint].transpose(0,2,1)+j[valid,joint,None]
    np.savez_compressed(output/'capsules.npz',timestamps=times,endpoints=endpoints,radii=capsule_radii,
                        valid=np.broadcast_to(valid[:,None],(n,len(SEGMENTS))),region_names=[name for name,_,_ in SEGMENTS],
                        coordinate_frame='configured_scene',units='m',placement='configured_not_calibrated')
    ET.ElementTree(root).write(output/'human.xml')
    (output/'smplh.yaml').write_text('xmlModelPath: '+json.dumps(str((output/'human.xml').resolve()))+'\n')
    metadata=dict(cache_format=2,body_model='smpl',joints=24,nq=99,frames=n,units='m',
                  timestamps='source_seconds',quaternion_order='wxyz',contacts=False,placement='configured_not_calibrated')
    (output/'metadata.json').write_text(json.dumps(metadata,indent=2)+'\n')
    return metadata


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--fit',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    args=p.parse_args();print(json.dumps(prepare(args.fit,args.output),indent=2))

if __name__=='__main__':main()
