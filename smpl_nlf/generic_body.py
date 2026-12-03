"""Prepare reusable live geometry for the checkpoint's default SMPL body."""

import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from .embedded import embedded_fitter, sha256
from .playback import CAPSULE_FIT_VERSION, prepare


def prepare_generic_body(checkpoint, topology, state):
    target = state / f'neutral-v{CAPSULE_FIT_VERSION}-{sha256(checkpoint)}-{sha256(topology)}'
    if target.is_dir():
        return target / 'fit', target / 'cache'

    state.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=state) as temporary:
        bundle = Path(temporary) / 'body'
        fit = bundle / 'fit'
        fit.mkdir(parents=True)
        model, _ = embedded_fitter(checkpoint, topology=topology)
        vertices = model.v_template.detach().cpu().numpy()
        joints = model.J_template.detach().cpu().numpy()
        weights = model.weights.detach().cpu().numpy()
        np.savez(
            fit / 'fit.npz',
            timestamps=[0.0],
            valid=[True],
            vertices=vertices[None],
            joints=joints[None],
            pose_rotvecs=np.zeros((1, 72), dtype=np.float32),
            shape_betas=np.zeros(model.num_betas, dtype=np.float32),
            rest_vertices=vertices,
            rest_joints=joints,
            parents=model.kintree_parents,
            faces=model.faces,
            weights=weights,
        )
        (fit / 'metadata.json').write_text(json.dumps({'model': model.provenance}))
        prepare(fit, bundle / 'cache')
        (bundle / 'cache' / 'smplh.yaml').write_text(
            'xmlModelPath: ' + json.dumps(str(target / 'cache' / 'human.xml')) + '\n'
        )
        try:
            bundle.rename(target)
        except OSError:
            if not target.is_dir():
                raise
    return target / 'fit', target / 'cache'
