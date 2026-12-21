import unittest
import numpy as np
from corridor import obstruction,settled
from frontier import Frontier
class PatrolTests(unittest.TestCase):
    def test_corridor(self):
        pts=np.c_[np.zeros(20),np.full(20,1.2),np.linspace(-.6,.45,20)]
        self.assertTrue(obstruction(pts,[0,1],1.9))
        self.assertFalse(obstruction(pts,[0,-1],1.9))
        self.assertFalse(obstruction(pts+[1,0,0],[0,1],1.9))
        self.assertFalse(obstruction(pts[:2],[0,1],1.9))
        self.assertFalse(obstruction(pts,[0,1],.9))
    def test_arrival(self):
        self.assertFalse(settled([.13,.01,.01],0,.01))
        self.assertFalse(settled([.01,.03,.03],0,.5))
        self.assertTrue(settled([.01,.03,.03],0,.05))
    def test_inferred_turn(self):
        for shift in (0,4.5):
            f=Frontier()
            x=np.linspace(0,2,200)
            q=np.vstack([np.c_[2+x*0,x+shift,x*0+2.2],np.c_[2+x,x*0+2+shift,x*0+2.2]])
            for i in range(6):f.update(i*.2,np.array([0,shift,2.3]),0,q)
            self.assertEqual(len(f.events),1)
            self.assertAlmostEqual(f.events[0]['point'][1],2+shift,places=2)
    def test_dropout(self):
        f=Frontier()
        for i in range(50):f.update(i,[0,0,2],0,np.empty((0,3)))
        self.assertFalse(f.events)
