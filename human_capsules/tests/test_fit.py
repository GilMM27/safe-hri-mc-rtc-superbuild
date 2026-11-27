import unittest
import numpy as np
from convert import fit
class FitTests(unittest.TestCase):
 def test_rigid_transform(self):
  x=np.random.default_rng(5).normal(size=(30,3));r=np.array([[0,-1,0],[1,0,0],[0,0,1.]])
  rotation,shift,error=fit(x,x@r.T+[1,2,3],np.full(30,.1))
  np.testing.assert_allclose(rotation,r,atol=1e-10);np.testing.assert_allclose(shift,[1,2,3],atol=1e-10)
  self.assertLess(error,1e-10)
 def test_degenerate(self):
  with self.assertRaises(ValueError):fit(np.zeros((5,3)),np.zeros((5,3)),np.zeros(5))
 def test_uncertainty_rejection(self):
  x=np.eye(3)
  with self.assertRaises(ValueError):fit(x,x,np.ones(3))
if __name__=='__main__':unittest.main()
