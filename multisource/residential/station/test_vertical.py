import unittest
from pathlib import Path
import numpy as np
from vertical_frontier import uprights
from network_audit import Coverage

class RiserTests(unittest.TestCase):
    def rows(self,times,span=1.6):
        z=np.linspace(2.8,2.8+span,60)
        for t in times:
            yield t,np.vstack([np.c_[z*0+2,z*0+u+.01*t,z] for u in (-4,1,2.4)])
    def test_shifted_risers(self):
        hits=uprights(self.rows(range(4)),2,2.5)
        self.assertEqual(len(hits),3)
        self.assertTrue(np.allclose([r['u'] for r in hits],[-4,1,2.4],atol=.04))
    def test_repeated_frames(self):
        self.assertFalse(uprights(self.rows([1,1,1,2]),2,2.5))
    def test_ignore_other_wall(self):
        self.assertFalse(uprights(self.rows(range(5)),2.4,2.5))
    def test_ignore_short_features(self):
        self.assertFalse(uprights(self.rows(range(5),.3),2,2.5))
    def test_no_design(self):
        for name in ('vertical_frontier.py','exploration_task.py'):
            s=Path(name).read_text()
            for token in ('layout.json','reference.csv','network_audit','model_states'):
                self.assertNotIn(token,s)

class AuditTests(unittest.TestCase):
    def setUp(self):
        self.score=Coverage([dict(id='W0Rise0',a=[0,0,0],b=[0,0,.2],radius=.052,length=.2)])
    def test_dedup(self):
        q=np.array([[.052,0,.05]]*40)
        for t in [0,1,1,0]:self.score.count(t,q)
        self.assertEqual(self.score.summary()['groups']['all']['ratio'],0.)
        self.score.count(2,q)
        self.assertEqual(self.score.summary()['groups']['all']['ratio'],.5)
    def test_distance(self):
        for t in range(5):self.score.count(t,np.array([[0.,0.,.05],[.13,0.,.15]]))
        self.assertEqual(self.score.summary()['groups']['all']['observed'],0.)

class TopologyTests(unittest.TestCase):
    def cloud(self,kind):
        y=np.linspace(0,2,400)
        x=y*0+3
        z=y*0+2
        q=[np.c_[x,y,z]]
        if kind in ('right','both'):q.append(np.c_[x+y,z,z])
        if kind in ('left','both'):q.append(np.c_[x-y,z,z])
        if kind=='drop':q.append(np.c_[x,z,z-.6*y])
        return np.vstack(q)
    def simulate(self,kind,times=range(6),yaw=0):
        from topology import Chain,Rotation
        c=Chain()
        R=Rotation.from_euler('z',yaw)
        for t in times:c.update(t*.25,np.array([0.,0.,2.]),yaw,R.apply(self.cloud(kind)))
        return c
    def test_left_first(self):
        c=self.simulate('left',yaw=np.pi/2)
        self.assertAlmostEqual(c.events[0]['next_yaw'],np.pi)
    def test_right(self):
        self.assertAlmostEqual(self.simulate('right').events[0]['next_yaw'],-np.pi/2)
    def test_early_drop(self):
        c=self.simulate('drop')
        self.assertTrue(c.done)
        self.assertIsNone(c.events[0]['next_yaw'])
    def test_ambiguous(self):
        self.assertFalse(self.simulate('both').events)
    def test_duplicate(self):
        self.assertFalse(self.simulate('left',[1]*8).events)
    def test_stale(self):
        self.assertFalse(self.simulate('left',[1,2,3,30,31,32]).events)
