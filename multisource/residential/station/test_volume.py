import unittest
from pathlib import Path
import numpy as np
from volume_flow import solve,sample
from volume_review import candidate,profile

class VolumeTests(unittest.TestCase):
    def test_balance(self):
        for wind in ([0.,0.],[.4,-1.],[-1.,.2]):
            g=solve([5.,4.,5.],np.zeros(2),[3.,0.,3.],wind,h=.6)
            self.assertLess(g['mass_error'],1e-6)
            self.assertLess(g['divergence'],1e-6)
            self.assertAlmostEqual(abs(g['c'][g['solid']]).max(),0)
            self.assertGreater(g['c'].min(),-1e-7)
    def test_height(self):
        g=solve([4.,4.,5.],np.zeros(2),[2.7,0.,2.],[0.,0.],h=.5)
        low,high,far=sample(g,[[2.7,0.,2.],[2.7,0.,4.],[100.,0.,0.]])
        self.assertGreater(low,high)
        self.assertEqual(far,0.)
    def test_bad_grid(self):
        with self.assertRaises(ValueError):solve([-1.,4.,5.],np.zeros(2),[0.,0.,1.],[0.,0.])
    def test_profile(self):
        z=np.linspace(2.,5.,65)
        rows=np.c_[z,z,z,z,np.exp(-((z-3.4)**2))]
        for r in (rows,rows[::-1]):self.assertAlmostEqual(profile(r),3.4,delta=.05)
        rows[:,4]=.08
        self.assertIsNone(profile(rows))
        rows[:,4]=z*.1
        self.assertIsNone(profile(rows))
    def test_ambiguity(self):
        z=np.linspace(2.4,4.1,200)
        q=np.c_[z*0+3,z*0+2,z,np.arange(len(z))%5]
        u=np.linspace(0.,4.,55)
        a=np.c_[u,0*u,u,u*0+2,.11*np.exp(-((u-2)**2))]
        h=dict(x=3.,z=2.,u=4.,lo=0.,hi=5.)
        self.assertIsNotNone(candidate(a,q,h,0,1))
        self.assertIsNone(candidate(a,np.vstack([q-[0,.5,0,0],q+[0,.5,0,0]]),h,0,1))
        self.assertIsNone(candidate(a,q[:8],h,0,1))
        a[:,4]=.001
        self.assertIsNone(candidate(a,q,h,0,1))
    def test_no_truth(self):
        source=Path('volume_review.py').read_text()
        for s in ('reference.csv','fixture.json','volume.npz','model_states','house_sizes','volume_flow'):
            self.assertNotIn(s,source)
    def test_large_offset(self):
        z=np.linspace(2.4,4.1,240)
        q=np.c_[z*0+3,z*0+4.38,z,np.arange(len(z))%11]
        u=np.linspace(0.,4.,55)
        a=np.c_[u,0*u,u,u*0+2,.11*np.exp(-((u-2)**2))]
        h=dict(x=3.,z=2.,u=4.,lo=0.,hi=6.)
        self.assertIsNone(candidate(a,q,h,0,1,False))
        self.assertTrue(candidate(a,q,h,0,1)['extended'])
        self.assertIsNone(candidate(a,np.vstack([q,q+[0,.5,0,0]]),h,0,1))
        self.assertIsNone(candidate(a,q,dict(h,hi=4.),0,1))
        q[:,3]%=5
        self.assertIsNone(candidate(a,q,h,0,1))
