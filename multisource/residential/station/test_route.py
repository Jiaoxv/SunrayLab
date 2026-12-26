import unittest
import numpy as np
from pipe_route import line,elbow

class RouteTests(unittest.TestCase):
    def setUp(self):
        self.rng=np.random.default_rng(10)
    def pipe(self,x,y,z,t):
        p=np.column_stack(np.broadcast_arrays(x,y,z,t)).astype(float)
        p[:,:3]+=self.rng.normal(0,.012,p[:,:3].shape)
        return p
    def test_shift_and_missing(self):
        for dx,dy in [(0,0),(4,-3),(-10,20)]:
            y=np.linspace(-2,3,600)+dy
            a=self.pipe(dx,y,1.8,np.arange(600)%6)
            h=line(a)
            self.assertIsNone(elbow(a,h))
            for n in (1,4):
                b=self.pipe(np.linspace(.1,2,160)+dx,dy+3,1.8,np.arange(160)%n)
                hit=elbow(np.vstack([a,b]),h)
                if n==1:self.assertIsNone(hit)
                else:self.assertAlmostEqual(hit['edge'],dy+3,places=2)
    def test_outliers(self):
        self.assertIsNone(line(np.empty((0,4))))
        a=self.pipe(np.arange(200)*.01,0,2,np.arange(200)%10)
        self.assertIsNone(line(a))
