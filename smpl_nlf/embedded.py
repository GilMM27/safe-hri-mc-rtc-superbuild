"""Checked adapter for the metre-valued SMPL model embedded in NLF-L."""
import hashlib
import pickle
from pathlib import Path
import numpy as np

PARENTS = [-1,0,0,0,1,2,3,4,5,6,7,8,9,9,9,12,13,14,16,17,18,19,20,21]


def sha256(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024*1024), b''):
            h.update(block)
    return h.hexdigest()


def embedded_fitter(checkpoint, device='cpu', topology=None):
    import torch
    from smplfitter.pt import BodyModel, BodyFitter

    import torchvision  # Register torchvision::nms before loading TorchScript.
    del torchvision
    source = torch.jit.load(str(checkpoint), map_location=device).body_models.smpl
    state = source.state_dict()
    expected = dict(v_template=(6890,3), shapedirs=(6890,3,10), posedirs=(6890,3,207),
                    J_regressor_post_lbs=(24,6890), J_template=(24,3), J_shapedirs=(24,3,10),
                    weights=(6890,24), kintree_parents_tensor=(24,),
                    kid_shapedir=(6890,3), kid_J_shapedir=(24,3))
    for name, shape in expected.items():
        if name not in state or tuple(state[name].shape) != shape:
            raise ValueError(f'Unsupported embedded SMPL tensor: {name}, expected {shape}')
        if not torch.isfinite(state[name]).all():
            raise ValueError(f'Nonfinite embedded tensor: {name}')
    parents = state['kintree_parents_tensor'].cpu().tolist()
    if parents[0] == 4294967295: parents[0] = -1
    if parents != PARENTS:
        raise ValueError('Unexpected SMPL joint hierarchy')
    height = float(torch.max(state['v_template'][:,1])-torch.min(state['v_template'][:,1]))
    if not 1.4 < height < 2.1:
        raise ValueError('Embedded template must use metres')
    model = BodyModel.__new__(BodyModel)
    torch.nn.Module.__init__(model)
    for name, value in state.items():
        model.register_buffer(name, value.detach().clone().to(device))
    model.model_name = 'smpl'; model.gender = 'embedded'; model.num_joints = 24
    model.num_vertices = 6890; model.num_betas = 10
    model.kintree_parents = parents
    model.vertex_subset = np.arange(6890); model.faces = None
    model.joint_names = ['pelvis']+[f'joint_{i}' for i in range(1,24)]
    model._has_kid_template = False
    model.provenance = dict(checkpoint_sha256=sha256(checkpoint),
                            template_sha256=hashlib.sha256(state['v_template'].cpu().numpy().tobytes()).hexdigest(),
                            units='m')
    if topology is not None:
        # Only load a trusted local licensed model; pickle is executable data.
        with Path(topology).open('rb') as stream:
            data = pickle.load(stream, encoding='latin1')
        candidate = np.asarray(data['posedirs'])[:,:,:189]
        reference = state['posedirs'].cpu().numpy()[:,:,:189]
        if candidate.shape != reference.shape or not np.allclose(candidate, reference, atol=1e-8, rtol=1e-6):
            raise ValueError('Topology vertex ordering is not verified by the body pose blendshapes')
        faces = np.asarray(data['f'])
        if faces.ndim != 2 or faces.shape[1] != 3 or not np.issubdtype(faces.dtype,np.integer) or faces.min()<0 or faces.max()>=6890:
            raise ValueError('Invalid topology faces')
        model.faces = faces.astype(np.int32)
        model.provenance.update(topology_sha256=sha256(topology),
                                topology_verification='189 matching body pose blendshape channels',
                                faces_sha256=hashlib.sha256(model.faces.tobytes()).hexdigest())
    return model, BodyFitter(model).to(device)
