import unittest
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from upright_lock import Uprights
from blind_policy import evidence,choice,world,closed

class SearchTest(unittest.TestCase):
    def test_corners(self):
        for s in (1,-1):
            for yaw in (0,np.pi/2,-np.pi,3*np.pi/2):
                a=np.linspace(0.,1.,300)
                t=np.arange(len(a))%4
                q=np.vstack([np.c_[a*0+3,s*3*a,2+a*0,t],np.c_[3+2*a,s*3+0*a,2+a*0,t]])
                h=evidence(q,world(yaw,s,0,.5,2.),yaw,s)
                self.assertEqual(choice(h),('corner',3.))
                point=world(yaw,s,h['x'],h['edge'],h['z'])
                self.assertTrue(np.allclose(point,Rotation.from_euler('z',yaw).apply([3,s*3,2])))
    def test_hide_corner(self):
        a=np.linspace(0.,1.,300)
        rows=np.c_[a*0+3,3*a,2+a*0,np.arange(len(a))%4]
        h=evidence(rows,[0.,.5,2.],0,1)
        self.assertEqual(choice(h)[0],'scan')
        rows[:,3]=0
        self.assertIsNone(evidence(rows,[0.,.5,2.],0,1))
    def test_closure(self):
        a=dict(x=2.5,z=2.,lo=-2.,hi=2.,u=-1.)
        self.assertTrue(closed(0,a,a,.0,2*np.pi,1))
        for h in [dict(a,x=4),dict(a,z=3),dict(a,lo=1),dict(a,u=-6)]:
            self.assertFalse(closed(0,a,h,0,0,1))
        self.assertFalse(closed(np.pi/2,a,a,0,0,1))
    def test_closure_tolerates_facade_x_shift(self):
        # On the far-side re-approach the fitted header can land on the building
        # facade behind the pipe, shifting x by <1.3 m; the loop must still close.
        first=dict(x=2.5,z=2.,lo=-2.,hi=2.,u=-1.)
        self.assertTrue(closed(0,first,dict(first,x=3.3),0,2*np.pi,1))
        self.assertFalse(closed(0,first,dict(first,x=4.0),0,2*np.pi,1))
    def test_no_reference(self):
        for src in ['blind_mission.py','blind_policy.py','upright_lock.py','wall_yaw.py']:
            for term in ('fixture.json','reference.csv','house_sizes','pad.json','model_states','layout.json','house_','west','east','north','south'):
                self.assertNotIn(term,Path(src).read_text())
    def test_anchor(self):
        m=Uprights()
        t=np.linspace(0.,1.,200)
        cloud=np.vstack([np.c_[t*0+2,t*2,t*0],np.c_[2+t*0,t*0,t+.2]])
        p=np.array([0.,0.,2.])
        R=Rotation.identity()
        m.update(1.,p,R,cloud)
        correction=m.update(1.1,p+[0,.08,0],R,cloud)
        self.assertLess(correction[1],0)
        self.assertLessEqual(abs(correction[1]),.045)
    def test_heading(self):
        from wall_yaw import estimate
        rng=np.random.default_rng(42)
        for angle in (.20,-.16,1.47,-2.99):
            u=np.linspace(-2,2,400)
            q=Rotation.from_euler('z',angle).apply(np.c_[u,u*0,u*0]+rng.normal(0,.008,(len(u),3)))
            b=0
            for _ in range(24):b=estimate(q,b)
            self.assertLess(abs(np.sin(2*(angle+b))),.01)
    def test_ignore_short_chords(self):
        from wall_yaw import estimate
        for n in (3,200):
            self.assertEqual(estimate(np.zeros((n,3)),.17),.17)
    def test_tracer(self):
        from tracer_flow import Flow
        for wind in ([1.,.2],[0.,0.],[-.8,-.1]):
            f=Flow(np.array([[-3.,-5.],[3.,5.]]),wind,h=.45)
            c=f.field([-3.,2.])
            self.assertLess(f.div,1e-10)
            self.assertGreaterEqual(c.min(),-1e-12)
            self.assertAlmostEqual(float((c*f.removal).sum()),1.,places=9)
            self.assertEqual(float(c[f.solid].sum()),0.)
            with self.assertRaises(ValueError):f.field([0.,0.])
    def test_inverse(self):
        from tracer_trial import fit,response
        t=np.arange(15)
        a=response(t,np.eye(15,4))
        cand=np.arange(8).reshape(4,2)
        self.assertIsNone(fit(a,np.zeros(15),cand,.002))
        self.assertEqual(fit(a,a[:,1],cand,.002),[2,3])
    def test_branch_support(self):
        from unittest.mock import patch
        from blind_risers import extract
        edge=dict(a=[0.,0.,2.],b=[4.,0.,2.])
        z=np.linspace(2.23,3.57,101)
        q=np.c_[z*0+1.2,z*0+.03,z]
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            for k in range(6):Path(d,'frame_%d.npz'%k).touch()
            with patch('blind_risers.read',side_effect=lambda f:(float(f.stem[-1]),q)):
                r=extract(Path(d),[edge])
                self.assertEqual(len(r),1)
                self.assertAlmostEqual(r[0]['b'][2],3.55)
                self.assertEqual(r[0]['hits'],6)
            with patch('blind_risers.read',return_value=(1.,q)):
                self.assertFalse(extract(Path(d),[edge]))
    def test_mesh_units(self):
        from facade_check import surface
        import json
        for key,(lo,hi) in json.loads(Path('house_sizes.json').read_text()).items():
            _,half=surface(key)
            np.testing.assert_allclose(half,(np.subtract(hi,lo)/2)[:2],atol=.002)
    def test_isolated_mission(self):
        from unittest.mock import patch
        from blind_mission import run
        log=[]
        h=dict(x=2.7,z=2.3,lo=-1.,hi=2.,edge=None,u=0.)
        distant=dict(h,x=5.7,lo=2.3,hi=5.5)
        obs=[distant,h,h,dict(h,edge=2.)]
        def accept(*args):
            if obs:return obs.pop(0)
            raise RuntimeError('test done')
        with patch('blind_mission.recent',return_value=None),patch('blind_mission.evidence',side_effect=accept):
            with self.assertRaisesRegex(RuntimeError,'test done'):
                run(None,lambda:np.zeros(3),lambda:0.,lambda *a,**k:None,lambda a:None,lambda k,v:log.append((k,v)),lambda s:None,lambda:None)
        self.assertEqual(log[0][0],'found')
        self.assertAlmostEqual(log[0][1]['yaw'],np.pi/2)
