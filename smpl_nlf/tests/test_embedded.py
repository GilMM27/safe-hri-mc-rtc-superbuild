import unittest
from .test_pipeline import CHECKPOINT
import torch
from smpl_nlf.embedded import embedded_fitter
@unittest.skipUnless(CHECKPOINT, 'Set NLF_SMPL_CHECKPOINT')
class EmbeddedFit(unittest.TestCase):
 def test_synthetic_reconstruction(self):
  model,fitter=embedded_fitter(CHECKPOINT)
  with torch.inference_mode():
   pose=torch.zeros(1,72);pose[0,48]=.3
   target=model(pose_rotvecs=pose,shape_betas=torch.zeros(1,10),trans=torch.tensor([[.2,.1,2.]]))
   result=fitter.fit(target['vertices'],target['joints'],num_iter=3)
   reconstruction=model(pose_rotvecs=result['pose_rotvecs'],shape_betas=result['shape_betas'],trans=result['trans'])
   error=torch.linalg.vector_norm(reconstruction['vertices']-target['vertices'],dim=-1).mean()
   self.assertLess(float(error),.01)
if __name__=='__main__':unittest.main()
