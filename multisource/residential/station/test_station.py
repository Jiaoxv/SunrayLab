"""Local numerical checks. Uses no ROS master and creates temporary files only."""
import csv,json,struct,tempfile,unittest
from pathlib import Path
import numpy as np
from slam import Mapper,laser,floor_plane,profiles
from features import features
from reconstruct import Incremental
from server import Feed

class StationTest(unittest.TestCase):
    def setUp(self):
        d=tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.folder=Path(d.name)
        self.rng=np.random.default_rng(22)
    def plane(self,z=2,n=420):
        a=self.rng.uniform(-3,3,(n,3));a[:,2]=-z+self.rng.normal(0,.003,n)
        return a
    def packet(self,t,depth):
        p=self.folder/('frame_%03d.npz'%t)
        np.savez(p,t=t,td=t-.01,p=[0.,0.,2.],velocity=[0.,0.,0.],scan=self.plane(),depth=depth,
            rotation=[0,0,0,1],rgb=np.full((*depth.shape,3),200,np.uint8),wall=3.,matches=25,revisit=0)
        return p
    def test_calibration(self):
        np.testing.assert_allclose(laser(np.array([[1.,0.,0.]])),[[.536,-.0155,.175-np.sqrt(.75)]],atol=1e-7)
    def test_canopy(self):
        clouds=np.vstack([self.plane(2.1,100),self.plane(.4,560)])
        self.assertAlmostEqual(floor_plane(clouds,2.)[2],-2.1,places=2)
        self.assertIsNone(floor_plane(self.plane(.4),2.))
    def test_kidnapped_frame(self):
        m=Mapper()
        d=np.full((120,160),3.1)
        q=[0,0,0,1]
        a=m.step(1.,self.plane(),d,q,[0,0,0])
        self.assertIsNotNone(a)
        self.assertIsNone(m.step(1.,self.plane(),d,q,[0,0,0]))
        self.assertIsNone(m.step(.9,self.plane(),d,q,[0,0,0]))
        self.assertEqual(len(m.path),1)
    def test_unknown_offset(self):
        for wall in (2.7,4.2):
            m=Mapper();q=[0,0,0,1]
            for i in range(11):
                d=np.full((120,160),wall-.13-.01*i)
                p=m.step(i*.1+1,self.plane(),d,q,[0,0,0])[0]
            self.assertAlmostEqual(m.wall,wall,places=4)
            self.assertAlmostEqual(p[0],.10,places=2)
    def test_profiles(self):
        z=np.arange(-1.2,1.2,.010)
        a=np.c_[2.5+0*z,self.rng.normal(.6,.022,len(z)),z]
        xs=profiles(a,[0,0,2],3.2)
        self.assertEqual(len(xs),1)
        self.assertLess(abs(xs[0]-.61),.033)
    def test_mesh_and_exports(self):
        z=np.full((48,64),2.9);z[:,32:]=1.9;z[11:21,8:16]=np.nan
        f=self.packet(1,z);a=Incremental()
        b=a.integrate(f)
        n=struct.unpack('<I',b[:4])[0];m=json.loads(b[4:n+4])
        self.assertEqual(len(b),4+n+m['n']*16+m['nf']*12)
        self.assertGreater(m['nf'],1000)
        tri=np.vstack(a.faces);xyz=np.vstack(a.positions)
        self.assertLess(np.ptp(xyz[tri,0],axis=1).max(),.09)
        self.assertRaises(ValueError,a.integrate,f)
        with np.load(f) as packet:contents={k:packet[k] for k in packet}
        np.savez(self.folder/'frame_002.npz',**dict(contents,t=2,td=1.99))
        a.integrate(self.folder/'frame_002.npz')
        self.assertEqual(a.history[-1]['n'],0)
        self.assertEqual(a.history[-1]['nf'],0)
        a.export(self.folder)
        raw=(self.folder/'Survey.glb').read_bytes()
        self.assertEqual(struct.unpack('<4sII',raw[:12]),(b'glTF',2,len(raw)))
        self.assertTrue((self.folder/'Survey.ply').read_bytes().startswith(b'ply'))
    def test_replay_without_world(self):
        self.packet(1,np.full((48,64),2.))
        feed=Feed(self.folder)
        feed.update();feed.update()
        self.assertEqual(len(feed.chunks),1)
        (self.folder/'exit.txt').write_text('0')
        self.packet(2,np.full((48,64),1.))
        self.assertTrue(feed.update())
        self.assertEqual(len(feed.chunks),2)
        self.assertTrue(feed.details['success'])
    def test_reject_short_and_parallel(self):
        rows=[]
        for i in range(6):
            rows.extend([[i,1,2,1,2,0,1,0,.07,4],[i,1,2.4,1,4,0,1,0,.07,3],[i,1,2,2,3,0,0,1,.05,1.8]])
        rows.extend([[7,1,2,3,3,0,0,1,.05,2.1]]*4)
        p=self.folder/'tracks.csv'
        with p.open('w') as fd:
            w=csv.writer(fd)
            w.writerow('t_ns observed x y z ux uy uz r_m length_m'.split());w.writerows(rows)
        self.assertEqual([g['axis'] for g in features(p)],['y','z'])
    def test_no_oracle(self):
        root=Path(__file__).resolve().parent
        for file in ['slam','survey','live','reconstruct','features']:
            src=(root/(file+'.py')).read_text()
            for name in ('layout.json','reference.csv','model_states','get_model_state','.world\'','pad.json'):
                self.assertNotIn(name,src)

if __name__=='__main__':unittest.main()
