import unittest
from unittest.mock import patch
from pathlib import Path
import numpy as np
from branches import detect
from explore import next_view
from register import match

class NewTests(unittest.TestCase):
    def test_obstruction(self):
        with patch('explore.features',return_value=[]):
            self.assertIsNone(next_view(None,0.,12.))
        with patch('explore.features',return_value=[dict(axis='y',a=[2,-1,2],b=[2,4,2])]):
            self.assertIsNone(next_view(None,3.8,12.))
            self.assertAlmostEqual(next_view(None,2,3.)['y'],3.)
    def test_no_branch(self):
        g=dict(axis='z',a=[2,0,1],b=[2,0,5])
        a=np.zeros((200,3));a[:,0]=2.01;a[:,2]=np.linspace(1,5,200)
        self.assertFalse(detect([(0,1,None,a)],[g],{},{}))
    def test_branch(self):
        g=dict(axis='z',a=[2,0,1],b=[2,0,5])
        x,theta=np.meshgrid(np.linspace(2.12,2.51,18),np.linspace(-2,2,18))
        a=np.c_[x.ravel(),.03*np.sin(theta.ravel()),2.96+.03*np.cos(theta.ravel())]
        cloud=[(i,i,None,a) for i in range(6)]
        self.assertFalse(detect(cloud[:2],[g],{},{}))
        result=detect(cloud,[g],{},{});self.assertEqual(len(result),1)
        self.assertAlmostEqual(result[0]['r'],.03,places=3)
    def test_registration(self):
        a=np.random.default_rng(2).uniform([0,0,.4],[6,4,8],(2500,3))
        t=np.array([3.42,-7.28,0])
        self.assertLess(np.linalg.norm(match(a,a-t)[0]-t),.01)
