import unittest,json
from pathlib import Path
from multi_review import np,select
from defect_model import patch,predict,cv
from station_stream import update
from tempfile import TemporaryDirectory

class MultiTest(unittest.TestCase):
    def test_overlapping(self):
        u=np.linspace(0,6,100)
        rows=np.c_[u,0*u,u,u*0+2,.08+.08*np.exp(-u*u)]
        z=np.linspace(2.3,4,160)
        q=np.c_[z*0+3,z*0+5.6,z,np.arange(len(z))%8]
        args=(rows,q,dict(x=3.,z=2.,u=6.),0.,1,np.array([-1.,.14]))
        hit=select(*args,[])
        self.assertAlmostEqual(hit['u'],5.6)
        self.assertFalse(select(*args,[np.array([3.,5.55,2.])]))
        rows[:,-1]=0
        self.assertFalse(select(*args,[]))
    def test_stream(self):
        with TemporaryDirectory() as d:
            d=Path(d);a={}
            (d/'instrument.csv').write_text('t,x,y,z,signal\n1,0,0,0,0.04\n2,')
            (d/'events.json').write_text(json.dumps([[1,'localized',dict(point=[1,2,3]),[]]]))
            update(a,d)
            self.assertEqual(a['signal'],[[1.,.04]])
            self.assertEqual(a['gases'][0]['points'],[[1,2,3]])
    def test_classes(self):
        model=cv.ml.RTrees_load('defect.xml')
        for i in range(4):
            self.assertEqual(predict(model,patch(np.random.default_rng(85),i)),i)
    def test_reference_isolation(self):
        for key in ('volume.npz','fixture.json','model_states','reference.csv','house_3','rise1_','TRACER_CROSSWIND'):
            self.assertNotIn(key,Path('multi_review.py').read_text())
    def test_stream_during_cleanup(self):
        from unittest.mock import patch
        with TemporaryDirectory() as root:
            d=Path(root)/'fleet-demo';d.mkdir()
            (d/'exit.txt').write_text('0')
            live=Path(root)/'sunray-lab'/d.name;live.mkdir(parents=True)
            (live/'instrument.csv').write_text('t,x,y,z,signal\n1,0,0,0,0.04\n')
            a={}
            with patch.object(Path,'home',return_value=Path(root)):
                update(a,d)
            self.assertEqual(a['signal'],[[1.,.04]])
