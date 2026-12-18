"""Latest-observation live SMPL fitting and direct ROS 2 delivery to mc_rtc."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import secrets
import sys
import threading
import time
import numpy as np

from .live_packet import encode_packet


DEFAULT_MAX_FIT_RESIDUAL_M = 0.08


def validate_fit_residual(residual, maximum):
    """Reject failed or poorly fitted observations before they reach control."""
    if not np.isfinite(maximum) or maximum <= 0:
        raise ValueError('Maximum fit residual must be finite and positive')
    if not np.isfinite(residual) or residual > maximum:
        raise ValueError(f'Fit residual {residual:.4f} m exceeds {maximum:.4f} m')


def cache_identity(fit,cache):
    """Bind live packets to the exact fixed shape, template and face ordering."""
    with np.load(fit/'fit.npz',allow_pickle=False) as data:
        beta=data['shape_betas'].astype(np.float32)
        rest=data['rest_joints'].astype(np.float32)
        faces=data['faces'].astype(np.int32)
    metadata=json.loads((fit/'metadata.json').read_text())
    if not np.array_equal(faces,np.load(cache/'faces.npy',allow_pickle=False)):
        raise ValueError('Live cache and fitted topology differ')
    # Validate the cache skeleton against the chosen fixed shape.
    import xml.etree.ElementTree as ET
    root=ET.parse(cache/'human.xml').getroot()
    with np.load(fit/'fit.npz',allow_pickle=False) as data:parents=data['parents']
    for joint in range(1,24):
        body=root.find(f".//body[@name='smplh_body_{joint}']")
        if body is None or not np.allclose(np.fromstring(body.get('pos'),sep=' '),rest[joint]-rest[parents[joint]],atol=1e-7):
            raise ValueError('Live cache skeleton does not match the fixed shape')
    digest=hashlib.sha256(beta.tobytes()+rest.tobytes()+faces.tobytes()+metadata['model']['template_sha256'].encode()).hexdigest()
    identity=cache/'live_identity.txt'
    temporary=identity.with_name(identity.name+f'.{os.getpid()}.tmp')
    try:
        temporary.write_text(digest+'\n')
        os.replace(temporary,identity)
    finally:
        temporary.unlink(missing_ok=True)
    return digest,beta,metadata


def publish_pose(publisher,identity,session,sequence,source_time,received_at,valid,qpos=None,vertices=None):
    if len(identity)!=64:raise ValueError('Expected a SHA256 cache identity')
    if not np.isfinite([source_time,received_at]).all() or received_at<=0:raise ValueError('Invalid source timestamps')
    qpos=np.zeros(99,np.float32) if qpos is None else np.asarray(qpos,dtype='<f4')
    vertices=np.zeros((6890,3),np.float32) if vertices is None else np.asarray(vertices,dtype='<f4')
    if qpos.shape!=(99,) or vertices.shape!=(6890,3):raise ValueError('Invalid live geometry dimensions')
    if valid and (not np.isfinite(qpos).all() or not np.isfinite(vertices).all()):raise ValueError('Nonfinite live geometry')
    publisher.publish(encode_packet(identity, session, sequence, source_time, received_at, valid,
                                    qpos.tobytes(), vertices.tobytes()))


class LiveFitter:
    """One fitting worker; producer replaces queued observations instead of accumulating lag."""
    def __init__(self,checkpoint,fit,cache,placement,topic,metrics,device='cuda:0',
                 max_fit_residual_m=DEFAULT_MAX_FIT_RESIDUAL_M):
        from .embedded import embedded_fitter
        from .placement import resolve_placement
        from .ros_pose import PosePublisher

        validate_fit_residual(0.0,max_fit_residual_m)
        self.max_fit_residual_m=max_fit_residual_m
        self.identity,self.beta,self.metadata=cache_identity(fit,cache)
        self.model,self.fitter=embedded_fitter(checkpoint,device)
        if self.model.provenance['template_sha256']!=self.metadata['model']['template_sha256']:
            raise ValueError('Live fitting model and fixed-shape template differ')
        self.device=device;self.session=secrets.randbits(63)
        self.rotation,self.shift,self.target=resolve_placement(placement)
        self.condition=threading.Condition();self.pending=None;self.stopping=False
        self.dropped=0;self.completed=0;self.thread=threading.Thread(target=self.run,name='smpl-live-fitter')
        self.sequence=0;self.metrics=Path(metrics)
        self.metrics.parent.mkdir(parents=True,exist_ok=True)
        self.transport_error=None
        self.publisher=PosePublisher(topic)
        self.thread.start()

    def submit(self,prediction,rotation,source_time,received_at):
        if self.transport_error is not None:
            raise RuntimeError("SMPL ROS publisher failed") from self.transport_error
        self.sequence+=1
        fields=None
        if prediction is not None:
            fields={key:np.asarray(prediction[key]).copy() for key in ('smpl_vertices_camera_m','smpl_joints_camera_m','smpl_vertices_uncertainty','smpl_joints_uncertainty')}
            for key in ('smpl_vertices_camera_m','smpl_joints_camera_m'):fields[key]=fields[key]@rotation.T
        with self.condition:
            if self.pending is not None:self.dropped+=1
            self.pending=(self.sequence,float(source_time),float(received_at),fields)
            self.condition.notify()

    def fit(self,fields):
        import torch
        from scipy.spatial.transform import Rotation
        from .observations import sanitize

        v,vw=sanitize(fields['smpl_vertices_camera_m'],fields['smpl_vertices_uncertainty'])
        j,jw=sanitize(fields['smpl_joints_camera_m'],fields['smpl_joints_uncertainty'])
        if np.count_nonzero(vw)<100 or np.count_nonzero(jw)<4:raise ValueError('Insufficient live observations')
        def tensor(value):return torch.as_tensor(value,dtype=torch.float32,device=self.device)
        with torch.inference_mode():
            result=self.fitter.fit_with_known_shape(tensor(self.beta[None]),tensor(v[None]),tensor(j[None]),
                vertex_weights=tensor(vw[None]),joint_weights=tensor(jw[None]),num_iter=3,scale_fit=False)
            evaluated=self.model(pose_rotvecs=result['pose_rotvecs'],shape_betas=tensor(self.beta[None]),trans=result['trans'])
            pose=result['pose_rotvecs'][0].cpu().numpy();vertices=evaluated['vertices'][0].cpu().numpy();joints=evaluated['joints'][0].cpu().numpy()
        if not all(np.isfinite(value).all() for value in (pose,vertices,joints)):raise ValueError('Nonfinite live fit')
        residual=float(np.sqrt(np.sum(((vertices-v)**2).sum(-1)*vw)/vw.sum()))
        validate_fit_residual(residual,self.max_fit_residual_m)
        if self.shift is None:self.shift=self.target-self.rotation@joints[0]
        vertices=vertices@self.rotation.T+self.shift;joints=joints@self.rotation.T+self.shift
        matrices=Rotation.from_rotvec(pose.reshape(24,3)).as_matrix();matrices[0]=self.rotation@matrices[0]
        quaternion=Rotation.from_matrix(matrices).as_quat()[:,[3,0,1,2]]
        qpos=np.r_[joints[0],quaternion.ravel()].astype(np.float32)
        return qpos,vertices.astype(np.float32),residual

    def run(self):
        with self.metrics.open('a',buffering=1) as log:
            while True:
                with self.condition:
                    self.condition.wait_for(lambda:self.pending is not None or self.stopping)
                    if self.stopping:break
                    sequence,source_time,received_at,fields=self.pending;self.pending=None
                start=time.monotonic();valid=False;error=None;qpos=vertices=None;residual=None
                try:
                    if fields is not None:qpos,vertices,residual=self.fit(fields);valid=True
                except Exception as exc:error=f'{type(exc).__name__}: {exc}'
                try:
                    publish_pose(self.publisher,self.identity,self.session,sequence,source_time,received_at,valid,qpos,vertices)
                except Exception as exc:
                    self.transport_error=exc
                    error=f'Transport: {exc}';valid=False
                self.completed+=1
                row=dict(sequence=sequence,source_time_s=source_time,source_received_monotonic_s=received_at,
                         published_monotonic_s=time.monotonic(),valid=valid,error=error,residual_m=residual,
                         fit_s=time.monotonic()-start,source_age_s=time.monotonic()-received_at,dropped=self.dropped,
                         root_position_m=qpos[:3].tolist() if valid else None)
                log.write(json.dumps(row)+'\n')
                if self.transport_error is not None:
                    break
                if self.completed==1 or self.completed%50==0:
                    print(f"[SMPL LIVE] sequence={sequence} valid={valid} age={row['source_age_s']:.3f}s residual={residual} dropped={self.dropped}",flush=True)

    def close(self):
        with self.condition:self.stopping=True;self.condition.notify()
        self.thread.join()
        self.publisher.close()
        if self.transport_error is not None:
            raise RuntimeError("SMPL ROS publisher failed") from self.transport_error


def recovery_tracker(base):
    class LiveRecoveryTracker(base):
        def reject(self,validation,reason=None):
            result=super().reject(validation,reason)
            # A moderate but consistently rejected NLF score must not hold forever.
            # Keep all acceptance checks; only permit the runner's YOLO redetection.
            if self.state=='hold' and self.consecutive_rejections>=self.config.target_recover_bad_frames:
                self.state='recover'
                result=dict(result,tracker_state='recover',rejection_phase='active_recover')
            return result
    return LiveRecoveryTracker


class LegacyPreview:
    def __init__(self, source):
        from types import SimpleNamespace
        from analyses.so3_orientation.async_viewer import AsyncIntegratedViewer

        self.viewer = AsyncIntegratedViewer(source.shm_socket, source.frame_width, source.frame_height, source.fps)
        self.viewer.source = SimpleNamespace(width=source.frame_width, height=source.frame_height,
                                             original=None, rectification_s=0.)
        self.closed = False

    @property
    def last_render_s(self):
        return self.viewer.last_render_s

    @property
    def frame_interval_s(self):
        return self.viewer.frame_interval_s

    def __call__(self, frame, tangent, prediction, metadata):
        self.viewer.source.original = frame
        return self.viewer(frame, tangent, prediction, metadata)

    def close(self):
        if not self.closed:
            self.closed = True
            self.viewer.close()


def install_runner(live):
    from pano2kinematics.methods.v2 import runner
    from pano2kinematics.methods.v2 import cubemap_initialization
    from analyses.so3_orientation.so3_adapter import RectifiedSource
    from .fused_projection import LivePhysicalSource, ReducedRectifiedViewer, draw_compact_overlay, project_physical_erp
    from .async_output import AsyncV2OutputWriter
    original=runner._run_erp_source
    def run(source,**options):
        previous=options.get('prediction_output_callback');export=options['prediction_export_transform']
        options['target_lock_class']=recovery_tracker(options['target_lock_class'])
        physical=source.source if isinstance(source,RectifiedSource) else source
        fused=(os.environ.get('SMPL_NLF_FUSED_PROJECTION','1')!='0' and
               isinstance(source,RectifiedSource) and source.is_live and
               str(options['device']).startswith('cuda'))
        if fused:
            source=LivePhysicalSource(source)
            if options.get('frame_viewer') is not None:
                options['frame_viewer']=ReducedRectifiedViewer(options['frame_viewer'],export.basis)
        def callback(**frame):
            result=previous(**frame) if previous is not None else None
            received=(physical.started_at+frame['timestamp_s']) if physical.started_at is not None else time.monotonic()
            live.submit(frame['prediction'],export.c0_from_cv(frame['state_used']),frame['timestamp_s'],received)
            return result
        options['prediction_output_callback']=callback
        if options.get('initialization_mode') == 'live_yolo' and options.get('display'):
            # Keep OpenCV window calls out of the inference process, including YOLO bootstrap.
            preview = LegacyPreview(physical)
            options.update(display=False, frame_viewer=preview)
            try:
                return original(source, **options)
            finally:
                preview.close()
        if not fused:return original(source,**options)
        original_project=runner._project_tangent
        original_overlay=runner._draw_local_overlay
        original_recover=cubemap_initialization.initialize_view_from_cubemap
        original_yolo_recover=runner.initialize_live_view_from_yolo
        original_writer=runner.V2OutputWriter
        def project(frame,state,size,torch,device):
            if source.physical_tracking:
                return project_physical_erp(frame,state,size,export.basis,device)
            return original_project(frame,state,size,torch,device)
        def recover(recovery_source,frame,**kwargs):
            if recovery_source is source and source.physical_tracking:
                return source.recover(original_recover,frame,**kwargs)
            return original_recover(recovery_source,frame,**kwargs)
        def recover_yolo(recovery_source,frame,**kwargs):
            if recovery_source is source and source.physical_tracking:
                return source.recover(original_yolo_recover,frame,**kwargs)
            return original_yolo_recover(recovery_source,frame,**kwargs)
        runner._project_tangent=project
        if os.environ.get('SMPL_NLF_ASYNC_OUTPUT','1')!='0':
            runner.V2OutputWriter=AsyncV2OutputWriter
        if options.get('frame_viewer') is not None and os.environ.get('SMPL_NLF_COMPACT_OVERLAY','1')!='0':
            runner._draw_local_overlay=lambda *args,**kwargs:draw_compact_overlay(original_overlay,*args,**kwargs)
        cubemap_initialization.initialize_view_from_cubemap=recover
        runner.initialize_live_view_from_yolo=recover_yolo
        try:return original(source,**options)
        finally:
            runner._project_tangent=original_project
            runner._draw_local_overlay=original_overlay
            runner.V2OutputWriter=original_writer
            cubemap_initialization.initialize_view_from_cubemap=original_recover
            runner.initialize_live_view_from_yolo=original_yolo_recover
    runner._run_erp_source=run


def install_resumed_orientation(manifest_path):
    from analyses.so3_orientation import so3_adapter
    from pano2kinematics.methods.v2 import panoramics_runtime,runner
    manifest=json.loads(manifest_path.read_text())
    evidence=manifest['localization_initialization']
    if evidence.get('nlf_orientation',{}).get('accepted') is not True:
        raise ValueError('Only an accepted SO(3) camera orientation can be resumed')
    basis=so3_adapter.validate_rotation(evidence['physical_erp_from_rectified_erp'])
    def resumed(spec,args,root,rtosim=None):
        if rtosim is not None:raise ValueError('Live resumed orientation requires --no-rtosim')
        resolve=lambda path:Path(path) if Path(path).is_absolute() else Path(root)/path
        expected=manifest.get('source',{}).get('shm_socket')
        socket=args.shm_socket or spec['erp']['shm_socket']
        if expected!=socket:raise ValueError('Resumed orientation must use the same camera stream socket')
        config=panoramics_runtime.load_config(resolve(spec['pipeline_config']))
        physical=so3_adapter._open_source(spec,args,resolve)
        ok,first=physical.read()
        if not ok:physical.close();raise RuntimeError('No camera frame available for live resume')
        if first.shape[:2]!=(manifest['erp_height'],manifest['erp_width']):
            physical.close();raise ValueError('Resumed camera dimensions differ')
        source=so3_adapter.RectifiedSource(physical,first,basis)
        export=so3_adapter.OriginalCameraExport(basis,first.shape[1],first.shape[0])
        viewer=None
        if args.display:
            from analyses.so3_orientation.async_viewer import AsyncIntegratedViewer
            viewer=AsyncIntegratedViewer(socket,first.shape[1],first.shape[0],source.fps)
            viewer.source=source
        options=dict(panoramics_runtime._RUNTIME_OPTIONS)
        options.update(output_root=resolve(args.output_root),weights_path=resolve(spec['nlf']['weights']),config=config,
            device=args.device,max_frames=args.max_frames,display=False,overwrite=args.overwrite,
            frame_viewer=viewer,initialization_mode='live_yolo',init_from_cubemap=True,
            cubemap_options=dict(side=args.cubemap_face_size,fov=args.cubemap_fov,half=args.cubemap_half),
            yolo_weights=resolve(spec['detection']['yolo_weights']),prediction_export_transform=export,
            initialization_metadata_extra=dict(mode='live_resumed_so3',reused_accepted_orientation_from=str(manifest_path.resolve()),
                physical_erp_from_rectified_erp=basis.tolist(),camera_orientation_reused=True,gravity_alignment_claimed=False),
            coordinate_contract=dict(panoramics_runtime._RUNTIME_OPTIONS['coordinate_contract'],
                inference_frame='current_tangent_of_fixed_body_up_ERP',stored_metric_point_frame='original_physical_C0_x_right_y_down_z_forward',
                original_C0_rotation_in_frame_metadata=True,gravity_alignment_claimed=False))
        print(f'[SMPL LIVE] Reusing accepted camera orientation from {manifest_path}; detecting current target without a T-pose',flush=True)
        try:return runner._run_erp_source(source,**options)
        finally:
            source.close()
            if viewer is not None:viewer.close()
    so3_adapter.run_so3=resumed


def main():
    import torch
    from .panoramics import use_checkout
    from .placement import load_placement

    p=argparse.ArgumentParser(add_help=False,allow_abbrev=False)
    for name in ('shape-fit','cache','placement','metrics'):p.add_argument('--live-'+name,type=Path,required=True)
    p.add_argument('--live-topic',required=True)
    p.add_argument('--panoramics-root',type=Path,required=True);p.add_argument('--smpl-checkpoint',type=Path,required=True)
    p.add_argument('--device',default='cuda:0')
    p.add_argument('--live-fit-device',default='cpu')
    p.add_argument('--live-max-fit-residual-m',type=float,default=DEFAULT_MAX_FIT_RESIDUAL_M)
    p.add_argument('--live-resume-initialization',type=Path)
    args,rest=p.parse_known_args()
    if '--smpl-output' not in rest:p.error('Live fitting requires --smpl-output')
    if '--live' not in rest:p.error('Live fitting requires a live camera source')
    root=args.panoramics_root.resolve();use_checkout(root)
    torch.set_num_threads(2)
    live=LiveFitter(args.smpl_checkpoint,args.live_shape_fit,args.live_cache,load_placement(args.live_placement),
                    args.live_topic,args.live_metrics,args.live_fit_device,args.live_max_fit_residual_m)
    try:
        install_runner(live)
        if args.live_resume_initialization is not None:install_resumed_orientation(args.live_resume_initialization)
        from . import record
        sys.argv=[sys.argv[0],'--panoramics-root',str(root),'--smpl-checkpoint',str(args.smpl_checkpoint),'--device',args.device,*rest]
        return record.main()
    finally:live.close()

if __name__=='__main__':raise SystemExit(main())
