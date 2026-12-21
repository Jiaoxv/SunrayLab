import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from loop_slam import LoopMapper
class LoopChecks(unittest.TestCase):
    def test_turns(self):
        rng=np.random.default_rng(1)
        scene=rng.uniform(-3,3,(2500,3))
        scene[:1400,2]=-.07
        scene[1400:,2]=np.abs(scene[1400:,2])+1
        mapper=LoopMapper()
        d=np.full((120,160),np.nan)
        for i,yaw in enumerate(np.linspace(0,-np.pi,32)):
            R=Rotation.from_euler('z',yaw)
            v=mapper.step(1+.1*i,R.inv().apply(scene),d,R.as_quat(),np.zeros(3))
            self.assertLess(np.linalg.norm(v[0]-[0,0,.07]),.005)
        self.assertGreater(mapper.conf,100)
    def test_no_bootstrap_without_ground(self):
        mapper=LoopMapper()
        self.assertIsNone(mapper.step(1,np.ones((300,3)),np.ones((120,160)),[0,0,0,1],np.zeros(3)))
    def test_inputs(self):
        from pathlib import Path
        for f in ('loop_live.py','loop_slam.py','loop_task.py'):
            src=Path(f).read_text()
            for token in ('layout.json','model_states','reference.csv','pad.json','get_model_state'):
                self.assertNotIn(token,src)
