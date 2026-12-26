import unittest
from pathlib import Path
import numpy as np
from cloud_nav import axes,portal,steer
from graph_slam import solve,register,cKDTree
from gust import invert

class LocalPathTests(unittest.TestCase):
    def test_shifted_corner(self):
        for shift in ([2.,1.],[-5.,7.]):
            p=np.array(shift)
            x=portal(p,0,-np.pi/2,(2.,1.))
            np.testing.assert_allclose(x,p+[-2,1],atol=1e-10)
            y=portal(p,np.pi/2,0,(2.,1.))
            np.testing.assert_allclose(y,p+[-1,-2],atol=1e-10)
    def test_bad_turn(self):
        with self.assertRaises(ValueError):portal([0,0],0,.1,(2,1))
    def test_blocked(self):
        y=np.linspace(-3.,3.,100)
        wall=np.c_[0*y+.82,y,0*y]
        self.assertIsNone(steer(wall,np.array([3.,0.]),.4))
        self.assertIsNone(steer([],np.array([3.,0.]),.4))
    def test_deflect(self):
        for s in (-1.,1.):
            step,gap,offset=steer([[1.,.12*s,0.]],np.array([3.,0.]),.45)
            self.assertGreaterEqual(gap,.64)
            self.assertLess(step[1]*s,0.)
            self.assertLessEqual(np.linalg.norm(step),.45001)
    def test_clear(self):
        step,gap,offset=steer([[1.,0,1.5],[2.,3.,0]],np.array([.25,0.]),.45)
        self.assertEqual(offset,0.)
        np.testing.assert_allclose(step,[.25,0])
    def test_no_design_or_fixed_corridor(self):
        for name in ('cloud_nav.py','cloud_mission.py','graph_slam.py'):
            s=Path(name).read_text()
            for token in ('layout.json','reference.csv','model_states','pad.json','17.35','28.9','27.2','18.12'):
                self.assertNotIn(token,s)

class GraphTests(unittest.TestCase):
    def test_translate(self):
        y,z=np.mgrid[0.:3.:.1,0.:1.:.1]
        cloud=np.c_[y.ravel()*0,y.ravel(),z.ravel()]
        n=np.tile([1.,0.,0.],(len(cloud),1))
        edge=register((cKDTree(cloud),n),(cKDTree(cloud+[.06,0,0]),n))
        self.assertEqual(len(edge),1)
        a=solve(2,[(0,1,*edge[0])])
        self.assertLess(a[1,0],-.035)
        self.assertAlmostEqual(a[1,1],0.)
    def test_no_correspondence(self):
        a=np.zeros((50,3))
        self.assertIsNone(register((cKDTree(a),a),(cKDTree(a+4),a)))
    def test_anchor(self):
        z=solve(5,[])
        self.assertAlmostEqual(float(np.linalg.norm(z)),0.)

class GasTimeTests(unittest.TestCase):
    def test_clock(self):
        import sys
        sys.path.insert(0,str(Path.cwd().parent))
        t=np.arange(10.)
        with self.assertRaises(ValueError):invert(None,t,None,None,None,t-.1)

class FloorTests(unittest.TestCase):
    def test_reject_canopy(self):
        from floor_guard import floor
        rng=np.random.default_rng(3)
        roof=np.c_[rng.uniform(-2.,2.,(300,2)),rng.normal(-6.82,.002,300)]
        self.assertIsNone(floor(roof,7.))
        ground=np.c_[rng.uniform(-2.,2.,(60,2)),rng.normal(-7.,.002,60)]
        self.assertAlmostEqual(-floor(np.vstack([ground,roof]),7.)[2],7.,places=2)
    def test_insufficient(self):
        from floor_guard import floor
        self.assertIsNone(floor(np.array([[1.,0.,-7.]]*14),7.))
    def test_sloped_floor(self):
        from floor_guard import floor
        rng=np.random.default_rng(9)
        xy=rng.uniform(-2.,2.,(280,2))
        q=np.c_[xy,-5.+.005*xy[:,1]]
        self.assertAlmostEqual(-floor(q,5.)[2],5.,places=3)

class ExportTests(unittest.TestCase):
    def test_interpolated_shift(self):
        from graph_export import export
        from unittest.mock import patch
        import tempfile
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp)
            np.savetxt(d/'offsets.csv',[[0,0,0],[1,.02,.04],[2,.06,.12]],delimiter=',',header='t,dx,dy')
            (d/'frame_00001500.npz').touch()
            with patch('graph_export.Incremental') as factory:
                export(d,d)
                tr=factory.return_value.integrate.call_args[0][1]
                np.testing.assert_allclose(tr[1],[.04,.08,0])
