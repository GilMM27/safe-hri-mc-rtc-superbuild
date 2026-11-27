"""Opt-in dense recording through the unchanged PANORAMICS SO(3) runner."""
import argparse
import importlib.util
import os
import hashlib
import json
import sys
from pathlib import Path
import numpy as np
from .embedded import embedded_fitter, sha256
from .observations import DENSE_KEYS, dense_runtime


def main():
    p = argparse.ArgumentParser(add_help=False)
    p.add_argument('--smpl-output',action='store_true')
    p.add_argument('--panoramics-root',type=Path,required=True)
    p.add_argument('--smpl-checkpoint',type=Path,required=True)
    args, rest = p.parse_known_args()
    root = args.panoramics_root.resolve()
    sys.path[:0] = [str(root),str(root/'scripts'),str(root/'deps/pano2kinematics')]
    plugins=root/'local_install/gstreamer'
    if (plugins/'libgstshm.so').is_file():
        os.environ['GST_PLUGIN_PATH']=str(plugins)+os.pathsep+os.environ.get('GST_PLUGIN_PATH','')
    if args.smpl_output:
        if '--init-mode' not in rest or rest[rest.index('--init-mode')+1] != 'so3':
            p.error('--smpl-output requires --init-mode so3 for physical-camera export')
        model, fitter = embedded_fitter(args.smpl_checkpoint)
        regressor = model.J_regressor_post_lbs.cpu().numpy().copy()
        provenance = dict(model.provenance, canonical_sha256=sha256(root/'deps/pano2kinematics/pano2kinematics/models/canonical_verts/smpl.npy'),
                          vertex_ids=list(range(6890)), joint_ids=list(range(24)),
                          uncertainty_unit='nlf_score', coordinate_frame='physical_camera_C0_y_down',
                          query_order=['tracking_markers','tracking_support','smpl_vertices','smpl_joints'])
        provenance['joint_regressor_sha256']=hashlib.sha256(regressor.tobytes()).hexdigest()
        if '--config' in rest:
            import yaml
            configuration=yaml.safe_load(Path(rest[rest.index('--config')+1]).read_text())
            weights=Path(configuration['nlf']['weights'])
            provenance['inference_checkpoint_sha256']=sha256(weights if weights.is_absolute() else root/weights)
        del fitter, model
        from pano2kinematics.methods.v2 import panoramics_runtime
        from analyses.so3_orientation import so3_adapter
        options = panoramics_runtime._RUNTIME_OPTIONS
        options['runtime_class'] = dense_runtime(options['runtime_class'],regressor)
        options['prediction_output_keys'] = (*options['prediction_output_keys'],*DENSE_KEYS)
        options['coordinate_contract'] = dict(options['coordinate_contract'],smpl_output=provenance)
        so3_adapter.POINT_KEYS += ('smpl_vertices_camera_m','smpl_joints_camera_m')
    spec = importlib.util.spec_from_file_location('smpl_panoramics_entry',root/'scripts/run_panoramics.py')
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    sys.argv = [str(root/'scripts/run_panoramics.py'),*rest]
    code=module.main()
    if args.smpl_output and '--output-root' in rest:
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
