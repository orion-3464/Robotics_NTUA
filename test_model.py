import unittest
import numpy as np
from model import inverse,forward,steering


class RobotTests(unittest.TestCase):
    def test_roundtrip(self):
        for p in np.linspace([50,-5,85],[70,5,85],101):
            for sign in [-1,1]:
                np.testing.assert_allclose(forward(inverse(p,sign)),p,atol=1e-10)
        with self.assertRaises(ValueError):
            inverse([500,0,85])

    def test_sonar(self):
        for invalid in [0,-1,np.nan,np.inf]:
            self.assertEqual(steering(invalid,1),0)
        self.assertEqual(steering(.006,1),2)
        self.assertAlmostEqual(steering(1,1),1.1)

    def test_wrap_and_covariance(self):
        from estimator import step
        x,p = step(np.array([0,0,np.pi-.01]),np.eye(3),1,0,.1,-np.pi+.01)
        self.assertAlmostEqual(abs(x[2]),np.pi-.01,delta=.001)
        self.assertGreater(min(np.linalg.eigvalsh(p)),0)
        x,p = step(x,p,0,0,.1,None)
        self.assertTrue(np.all(np.isfinite(x)))
