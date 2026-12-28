"""Opt-in dense recording through PANORAMICS."""
import argparse
import importlib.util
import os
import hashlib
import json
import sys
from pathlib import Path
import numpy as np
from .panoramics import use_checkout
from .embedded import embedded_fitter, sha256
from .observations import DENSE_KEYS, dense_runtime


def main():
    p = argparse.ArgumentParser(add_help=False)
    p.add_argument('--smpl-output',action='store_true')
    p.add_argument('--landmarks-only',action='store_true')
    p.add_argument('--panoramics-root',type=Path,required=True)
    p.add_argument('--smpl-checkpoint',type=Path,required=True)
    p.add_argument('--init-mode',choices=('legacy','so3'))
    args, rest = p.parse_known_args()
    if args.smpl_output and args.landmarks_only:
        p.error('Choose one recording output format')
    if args.init_mode is not None:
        rest.extend(('--init-mode',args.init_mode))
    root = args.panoramics_root.resolve()
    use_checkout(root)
    plugins=root/'local_install/gstreamer'
    if (plugins/'libgstshm.so').is_file():
        os.environ['GST_PLUGIN_PATH']=str(plugins)+os.pathsep+os.environ.get('GST_PLUGIN_PATH','')
    if args.smpl_output or args.landmarks_only:
        if args.init_mode != 'so3' and not (args.init_mode == 'legacy' and '--live' in rest):
            p.error('Recording requires --init-mode so3 or --init-mode legacy with --live')
        if args.landmarks_only:
            import torch
            import torchvision  # Register checkpoint operators.
            checkpoint = torch.jit.load(str(args.smpl_checkpoint), map_location='cpu')
            regressor = checkpoint.body_models.smpl.J_regressor_post_lbs.detach().cpu().numpy().copy()
            del checkpoint
            model_provenance = dict(units='m', checkpoint_sha256=sha256(args.smpl_checkpoint))
        else:
            model, fitter = embedded_fitter(args.smpl_checkpoint)
            regressor = model.J_regressor_post_lbs.cpu().numpy().copy()
            model_provenance = model.provenance
        provenance = dict(model_provenance, canonical_sha256=sha256(root/'deps/pano2kinematics/pano2kinematics/models/canonical_verts/smpl.npy'),
                          vertex_ids=list(range(6890)), joint_ids=list(range(24)),
                          uncertainty_unit='nlf_score', coordinate_frame='physical_camera_C0_y_down',
                          query_order=['tracking_markers','tracking_support','smpl_vertices','smpl_joints'])
        provenance['joint_regressor_sha256']=hashlib.sha256(regressor.tobytes()).hexdigest()
        input_value_range = None
        if '--config' in rest:
            import yaml
            configuration=yaml.safe_load(Path(rest[rest.index('--config')+1]).read_text())
            nlf_config = configuration['nlf']
            input_value_range = nlf_config.get('input_value_range')
            if input_value_range not in (None, '0_1', '0_255'):
                p.error('nlf.input_value_range must be "0_1" or "0_255"')
            weights=Path(nlf_config['weights'])
            provenance['inference_checkpoint_sha256']=sha256(weights if weights.is_absolute() else root/weights)
        output_keys = DENSE_KEYS
        if args.landmarks_only:
            provenance['vertex_ids'] = []
            provenance['query_order'].remove('smpl_vertices')
            output_keys = tuple(key for key in DENSE_KEYS if 'joints' in key)
        else:
            del fitter, model
        from pano2kinematics.methods.v2 import panoramics_runtime
        from analyses.so3_orientation import so3_adapter
        options = panoramics_runtime._RUNTIME_OPTIONS
        options['runtime_class'] = dense_runtime(options['runtime_class'], regressor, input_value_range, landmarks_only=args.landmarks_only)
        options['prediction_output_keys'] = (*options['prediction_output_keys'],*output_keys)
        options['coordinate_contract'] = dict(options['coordinate_contract'],smpl_output=provenance)
        so3_adapter.POINT_KEYS += tuple(key for key in output_keys if key.endswith('_camera_m'))
        if args.init_mode == 'legacy':
            run_live_erp = panoramics_runtime.run_live_erp

            def run_legacy_with_camera_export(**kwargs):
                # Legacy tracks directly on the physical ERP.
                kwargs['prediction_export_transform'] = so3_adapter.OriginalCameraExport(
                    np.eye(3),kwargs['frame_width'],kwargs['frame_height'])
                kwargs['coordinate_contract'] = dict(
                    options['coordinate_contract'],
                    stored_metric_point_frame='original_physical_C0_x_right_y_down_z_forward',
                    original_C0_rotation_in_frame_metadata=True,
                    gravity_alignment_claimed=False)
                return run_live_erp(**kwargs)

            panoramics_runtime.run_live_erp = run_legacy_with_camera_export
    spec = importlib.util.spec_from_file_location('smpl_panoramics_entry',root/'scripts/run_panoramics.py')
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    sys.argv = [str(root/'scripts/run_panoramics.py'),*rest]
    code=module.main()
    if (args.smpl_output or args.landmarks_only) and '--output-root' in rest:
        output=Path(rest[rest.index('--output-root')+1])
        frames=output/'frames.jsonl'
        if frames.is_file():
            rows=[json.loads(line) for line in frames.read_text().splitlines()]
            for row in rows:row['smpl_frame_valid']=bool(row.get('prediction_path'))
            temporary=frames.with_suffix('.jsonl.tmp')
            temporary.write_text(''.join(json.dumps(row)+'\n' for row in rows));temporary.replace(frames)
    return code

if __name__ == '__main__':
    raise SystemExit(main())
