import unittest,json
from pathlib import Path
import multi_review
from multi_review import np,select,local_shape,tail_veto,candidates
from defect_model import patch,predict,cv
from station_stream import update
from volume_scenario import parse
from multi_audit import review_metrics
from tempfile import TemporaryDirectory
from unittest.mock import patch as mock_patch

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

    def test_fixed_scenario_parser(self):
        self.assertEqual(parse(''),[])
        self.assertEqual(parse('rise0_0:.44,rise0_1:.49'),[('rise0_0',.44),('rise0_1',.49)])
        with self.assertRaises(ValueError):parse('rise0_0:1.2')

    def test_zero_source_and_review_time_accounting(self):
        empty=review_metrics([],np.empty((0,3)))
        self.assertEqual(empty['false_alarms'],0)
        self.assertEqual(empty['review_durations_s'],[])
        events=[[10.,'anomaly',{'u':1.},[]],
            [15.,'localized',{'point':[1.,2.,3.]},[]],
            [20.,'arrive','free_tracer_resume',[]]]
        result=review_metrics(events,np.empty((0,3)))
        self.assertEqual(result['false_alarms'],1)
        self.assertEqual(result['review_durations_s'],[10.])
        self.assertEqual(result['reviews'][0]['outcome'],'localized')


class ShapeAdmissionTest(unittest.TestCase):
    """Regression guards for local-shape admission, spatial-context tail veto
    and weak-source active re-inspection. All use synthetic profiles only."""

    def test_local_shape_bump(self):
        along=np.linspace(0,6,240)
        v=.02+.12*np.exp(-(along-3.)**2/.3)
        s=local_shape(along,v,3.,0.)
        self.assertTrue(s['bump'])
        self.assertFalse(s['falling'])

    def test_local_shape_falling_tail(self):
        along=np.linspace(0,6,240)
        v=.02+.12*np.exp(-along/1.5)
        s=local_shape(along,v,4.,0.)
        self.assertTrue(s['falling'])
        self.assertFalse(s['bump'])

    def test_local_shape_rising_flank(self):
        along=np.linspace(0,6,240)
        v=.02+.12*np.exp(-(6-along)/1.5)
        s=local_shape(along,v,2.,0.)
        self.assertTrue(s['rising'])
        self.assertFalse(s['bump'])

    def test_tail_veto_requires_downwind_and_localized(self):
        falling=dict(bump=False,falling=True,rising=False,support=.05)
        p=np.array([3.,5.6,2.]); src=[np.array([3.,3.,2.])]; wind=np.array([-1.,.14])
        self.assertTrue(tail_veto(falling,p,src,wind))      # downwind tail -> veto
        self.assertFalse(tail_veto(falling,p,[],wind))      # no localized -> inactive
        self.assertFalse(tail_veto(falling,np.array([3.,1.,2.]),src,wind))  # upwind -> keep
        bump=dict(bump=True,falling=True,rising=False,support=.05)
        self.assertFalse(tail_veto(bump,p,src,wind))        # local excess -> preserved

    def _rising_case(self):
        y=np.linspace(0,6,200)
        rows=np.c_[y,y*0,y,y*0+2,.02+.10*(y/6.)**2]
        z=np.linspace(2.3,4,160)
        q=np.c_[z*0+3,z*0+5.6,z,np.arange(len(z))%8]
        return rows,q,dict(x=3.,z=2.,u=6.),0.,1,np.array([-1.,0.])

    def test_weak_revisit_admits_rising_flank(self):
        rows,q,h,yaw,sign,wind=self._rising_case()
        with mock_patch.object(multi_review,'WEAK_REVISIT',True):
            hit=select(rows,q,h,yaw,sign,wind,[])
            self.assertIsNotNone(hit)
            self.assertAlmostEqual(hit['u'],5.6)
        with mock_patch.object(multi_review,'WEAK_REVISIT',False):
            self.assertIsNone(select(rows,q,h,yaw,sign,wind,[]))

    def test_corner_guard_defers_wrap_tail(self):
        # A rising flank whose peak lies at the downwind corner (far from the
        # riser, outside the local window) is a corner-wrap tail and stays
        # deferred; the same flank with the corner far away is a mid-wall weak
        # source and is re-inspected. Geometry-only, no source truth.
        y=np.linspace(0,10,300)
        rows=np.c_[y,y*0,y,y*0+2,.02+.10*(y/10.)**2]   # monotonic climb, peak at y=10
        z=np.linspace(2.3,4,160)
        q=np.c_[z*0+3,z*0+5.6,z,np.arange(len(z))%8]   # riser at u=5.6
        yaw,sign,wind=0.,1,np.array([-1.,0.])
        h=dict(x=3.,z=2.,u=6.,hi=6.0)                  # corner 0.4 m past the riser
        with mock_patch.object(multi_review,'WEAK_REVISIT',True):
            self.assertIsNone(select(rows,q,h,yaw,sign,wind,[]))
        h['hi']=20.0                                   # corner far away -> re-inspect
        with mock_patch.object(multi_review,'WEAK_REVISIT',True):
            self.assertIsNotNone(select(rows,q,h,yaw,sign,wind,[]))

    def _falling_case(self):
        y=np.linspace(0,6,200)
        rows=np.c_[y,y*0,y,y*0+2,.02+.12*np.exp(-y/2.)]
        z=np.linspace(2.3,4,160)
        q=np.c_[z*0+3,z*0+5.6,z,np.arange(len(z))%8]
        return rows,q,dict(x=3.,z=2.,u=6.),0.,1,np.array([-1.,.14])

    def test_veto_removes_downwind_tail_only_with_localized(self):
        rows,q,h,yaw,sign,wind=self._falling_case()
        src=[np.array([3.,3.,2.])]
        with mock_patch.object(multi_review,'SHAPE_VETO',True):
            self.assertEqual(candidates(rows,q,h,yaw,sign,wind,[],src),[])
            self.assertIsNotNone(select(rows,q,h,yaw,sign,wind,[],[]))  # no localized -> keep
        with mock_patch.object(multi_review,'SHAPE_VETO',False):
            self.assertIsNotNone(select(rows,q,h,yaw,sign,wind,[],src))

    def test_zero_source_still_empty(self):
        rows,q,h,yaw,sign,wind=self._rising_case()
        rows[:,-1]=.001
        self.assertEqual(candidates(rows,q,h,yaw,sign,wind,[],[np.array([3.,3.,2.])]),[])
