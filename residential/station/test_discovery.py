import unittest
import numpy as np
from pathlib import Path
from frontier import Frontier
from online_frontier import endpoint

class DiscoveryTests(unittest.TestCase):
    def test_drop(self):
        f=Frontier();f.axis=2
        for i in range(7):
            u=np.linspace(0.,1.,200)
            q=np.vstack([np.c_[0*u+3,2*u,2+0*u],np.c_[3+0*u,2+0*u,2-u]])
            f.update(i*.25,np.array([-1.,0.,2.]),-np.pi,-q*[1,1,-1])
        self.assertEqual(f.events[0]['kind'],'drop')
        self.assertAlmostEqual(endpoint(f.events[0],-np.pi,1.),1.)
    def test_no_single_frame(self):
        f=Frontier();u=np.linspace(0,2,200)
        f.update(0.,np.array([0.,0.,2.]),0,np.vstack([np.c_[u*0+2,u,u*0+2],np.c_[u+2,u*0+2,u*0+2]]))
        self.assertFalse(f.events)
    def test_no_labels(self):
        for filename in ('exploration_task.py','online_frontier.py','frontier.py','patrol_live.py','patrol_slam.py'):
            s=Path(filename).read_text()
            for key in ('reference.csv','model_states','get_model_state','layout.json','expected_y','crossing.csv'):
                self.assertNotIn(key,s)
    def test_rotated_endpoint(self):
        self.assertAlmostEqual(endpoint({'point':[13.,2.,1.]},-np.pi/2,3.),10.)
