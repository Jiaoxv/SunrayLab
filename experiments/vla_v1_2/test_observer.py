import unittest
from observer import *
from ros_input import image
from types import SimpleNamespace
class Timing(unittest.TestCase):
    def setUp(self):
        self.obs=Observer('unit')
        self.frame=dict(t=1.,td=.99,depth=np.ones((120,160),'f'),rgb=np.zeros((120,160,3),'u1'),rotation=np.array([0,0,0,1]),velocity=np.zeros(3))
        self.pose(1.)
    def pose(self,t):
        self.obs.position(dict(t=t,x=t,y=0,z=0,label='free_scan'))
    def test_future(self):
        self.obs.frame(dict(self.frame,td=1.001))
        self.assertEqual(self.obs.skips['future_depth'],1)
        self.assertFalse(self.obs.pending)
    def test_delayed(self):
        self.obs.frame(self.frame)
        for a in [1.2,1.4,1.6,1.8,1.99]:self.pose(a)
        self.assertFalse(self.obs.scored)
        self.pose(2.1)
        np.testing.assert_allclose(self.obs.scored[0]['target'],[1,0,0])
    def test_gap(self):
        self.obs.frame(self.frame);self.pose(2)
        self.assertEqual(self.obs.skips['position_gap'],1)
    def test_stale(self):
        self.obs.frame(dict(self.frame,td=.6))
        self.assertEqual(self.obs.skips['stale_depth'],1)
    def test_invalid(self):
        self.obs.frame(dict(self.frame,velocity=np.full(3,np.nan)))
        self.assertFalse(self.obs.pending)
    def test_reorder(self):
        self.obs.frame(self.frame);self.obs.frame(self.frame)
        self.assertEqual(len(self.obs.pending),1)
    def test_endian_padding(self):
        a=np.full((240,321),1.75,'>f4')
        d=image(SimpleNamespace(height=240,width=320,step=1284,data=a.tobytes(),is_bigendian=True,encoding='32FC1'),True)
        self.assertEqual(d.shape,(120,160));self.assertTrue(np.all(d==1.75))
    def test_bgr(self):
        a=np.zeros((240,320,3),'u1');a[:,:,2]=255
        rgb=image(SimpleNamespace(height=240,width=320,step=960,data=a.tobytes(),encoding='bgr8'),False)
        self.assertEqual(rgb[0,0].tolist(),[255,0,0])
    def test_strict_subset(self):
        with (OUT/'timeline.csv').open(encoding='utf-8-sig') as f:
            expected={float(r['t']):float(r['candidate']) for r in csv.DictReader(f)}
        with (OUT/'stream_frames.csv').open(encoding='utf-8-sig') as f:
            actual={float(r['t']):float(r['error_cm']) for r in csv.DictReader(f)}
        self.assertEqual(expected.keys(),actual.keys())
        np.testing.assert_allclose(list(expected.values()),list(actual.values()),atol=.0001)
if __name__=='__main__':unittest.main(verbosity=2)

