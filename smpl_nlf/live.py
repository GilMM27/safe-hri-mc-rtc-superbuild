"""Track an articulated human from the latest NLF landmarks."""
import argparse
import json
import os
from pathlib import Path
import secrets
import sys
import threading
import time
import numpy as np

class LiveLandmarkTracker:
    """Keep only the latest observation while the articulated fit runs."""

    def __init__(self, urdf, placement, topic, metrics):
        from .landmark_fit import LandmarkFitter
        from .placement import resolve_placement
        from .ros_pose import PosePublisher

        self.fitter = LandmarkFitter(urdf)
        self.rotation, self.shift, self.target = resolve_placement(placement)
        self.session = secrets.randbits(63)
        self.sequence = 0
        self.previous = None
        self.condition = threading.Condition()
        self.pending = None
        self.stopping = False
        self.transport_error = None
        self.metrics = Path(metrics)
        self.metrics.parent.mkdir(parents=True, exist_ok=True)
        self.publisher = PosePublisher(topic)
        self.thread = threading.Thread(target=self.run, name='nlf-landmark-fit')
        self.thread.start()

    def submit(self, prediction, rotation, source_time, received_at):
        if self.transport_error is not None:
            raise RuntimeError('Human tracking publisher failed') from self.transport_error
        points = None
        uncertainty = None
        if prediction is not None:
            points = np.asarray(prediction['smpl_joints_camera_m']) @ rotation.T @ self.rotation.T
            uncertainty = np.asarray(prediction['smpl_joints_uncertainty']).copy()
        with self.condition:
            self.sequence += 1
            self.pending = (self.sequence, float(source_time), float(received_at), points, uncertainty)
            self.condition.notify()

    def run(self):
        from scipy.spatial.transform import Rotation

        with self.metrics.open('a', buffering=1) as log:
            while True:
                with self.condition:
                    self.condition.wait_for(lambda: self.pending is not None or self.stopping)
                    if self.stopping and self.pending is None:
                        return
                    sequence, source_time, received_at, points, uncertainty = self.pending
                    self.pending = None
                packet = dict(session=self.session, sequence=sequence, sourceTime=source_time,
                              receivedAt=received_at, valid=False)
                try:
                    if points is None:
                        raise ValueError('No tracked person')
                    shift = self.shift if self.shift is not None else self.target - points[0]
                    self.previous = self.fitter.fit(points + shift, uncertainty, self.previous)
                    self.shift = shift
                    q = self.previous
                    packet.update(valid=True, position=q[:3].tolist(),
                                  orientation=Rotation.from_rotvec(q[3:6]).as_quat()[[3, 0, 1, 2]].tolist(),
                                  joints=dict(zip(self.fitter.joint_names, q[6:].tolist())))
                except ValueError as error:
                    # Keep the last accepted fit as the seed when landmarks return.
                    log.write(json.dumps(dict(sequence=sequence, error=str(error)))+'\n')
                try:
                    self.publisher.publish(json.dumps(packet, allow_nan=False).encode())
                except Exception as error:
                    self.transport_error = error
                    return
                log.write(json.dumps(dict(sequence=sequence, valid=packet['valid'],
                                          source_age_s=time.monotonic() - received_at))+'\n')

    def close(self):
        with self.condition:
            self.stopping = True
            self.condition.notify()
        self.thread.join()
        self.publisher.close()
        if self.transport_error is not None:
            raise RuntimeError('Human tracking publisher failed') from self.transport_error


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
        print(f'[NLF TRACKING] Reusing accepted camera orientation from {manifest_path}; detecting current target without a T-pose',flush=True)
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
    for name in ('human-urdf','placement','metrics'):p.add_argument('--live-'+name,type=Path,required=True)
    p.add_argument('--live-topic',required=True)
    p.add_argument('--panoramics-root',type=Path,required=True);p.add_argument('--smpl-checkpoint',type=Path,required=True)
    p.add_argument('--device',default='cuda:0')
    p.add_argument('--live-resume-initialization',type=Path)
    args,rest=p.parse_known_args()
    if '--live' not in rest:p.error('Live fitting requires a live camera source')
    root=args.panoramics_root.resolve();use_checkout(root)
    torch.set_num_threads(2)
    live=LiveLandmarkTracker(args.live_human_urdf,load_placement(args.live_placement),
                             args.live_topic,args.live_metrics)
    try:
        install_runner(live)
        if args.live_resume_initialization is not None:install_resumed_orientation(args.live_resume_initialization)
        from . import record
        sys.argv=[sys.argv[0],'--panoramics-root',str(root),'--smpl-checkpoint',str(args.smpl_checkpoint),'--device',args.device,'--landmarks-only',*rest]
        return record.main()
    finally:live.close()

if __name__=='__main__':raise SystemExit(main())
