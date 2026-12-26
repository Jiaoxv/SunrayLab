"""Regression controls on private copies. No flight or ROS access."""
import csv,json,shutil,tempfile,unittest
from pathlib import Path
import xml.etree.ElementTree as E
import numpy as np
from geometry import elevation,detour,clearance
from audit import audit
from gas import plume,source
from wall_gas import domain
from joint_fit import changing_wind
from contextlib import redirect_stdout
from io import StringIO

ROOT=Path(__file__).resolve().parent
R=ROOT/'results'/'fleet-TuBLU7e2'
class TestFacade(unittest.TestCase):
    def test_floor_reacquisition(self):
        rng=np.random.default_rng(71)
        for height in [.041,.14,.55,2.6,4.7]:
            xy=rng.uniform(-2.,2.,(1450,2))
            z=.02*xy[:,0]-.01*xy[:,1]-height+rng.normal(0,.001,len(xy))
            cloud=np.vstack([np.c_[xy,z],rng.uniform(.1,3,(300,3))])
            self.assertAlmostEqual(elevation(cloud,-.15 if height<1 else height),height,delta=.004)
        self.assertTrue(np.isnan(elevation(np.zeros((0,3)),1)))
    def test_standoff(self):
        x=np.array([-3.2,-6.3,2.75]);g=np.array([-3.2,-3.4,2.75])
        for u in np.linspace(-3.2,-2.55,9):
            c=np.array([u,-4.85]);path=detour(x,g,c)
            self.assertGreaterEqual(min(clearance(p,q,c) for p,q in zip([x]+path,path)),.92)
    def test_mesh_graph(self):
        d=json.loads((ROOT/'layout.json').read_text())
        xml=E.parse(ROOT/'residential.world')
        self.assertEqual(len(d['edges']),91)
        self.assertAlmostEqual(sum(e['length'] for e in d['edges']),159.12)
        for e in d['edges']:
            self.assertIsNotNone(xml.find(".//collision[@name='%s']"%e['id']))
        self.assertEqual(len([x for x in xml.iter('collision') if 'Sleeve' in x.get('name')]),36)
    def test_constant_wind(self):
        s=domain(True);p=np.random.default_rng(25).uniform([-4.,-6.,2.3],[-2.,5.,3.],(250,3))
        src=source(s,[.98,6.92,11.25])
        np.testing.assert_allclose(plume(p,src,s.c),changing_wind(p,src,np.tile(s.c['wind_xy'],(len(p),1)),s.c))
    def test_no_pose_topic_in_controller(self):
        for name in ['inspect_wall.py','fusion.py']:
            code=(ROOT/name).read_text()
            for forbidden in ('model_states','link_states','reference.csv','get_model_state'):
                self.assertNotIn(forbidden,code)
    def test_acceptance(self):
        for broken in ('intact','landing','height','lidar','depth','tracks','goal','source','ego','rebound'):
            with self.subTest(broken=broken),tempfile.TemporaryDirectory() as tmp,redirect_stdout(StringIO()):
                f=Path(tmp)
                for name in ['flight.csv','tracks.csv','reference.csv','fusion.csv','vehicle.log','events.json','gas_report.json','layout.json','task.log','ego.log','exit.txt']:
                    shutil.copy(R/name,f/name)
                if broken=='landing':(f/'vehicle.log').write_text('')
                if broken=='tracks':(f/'tracks.csv').write_text('')
                if broken=='ego':(f/'ego.log').write_text('')
                if broken in ('goal','source'):
                    p=f/('events.json' if broken=='goal' else 'gas_report.json')
                    data=json.loads(p.read_text())
                    if broken=='goal':data=[r for r in data if not (r[1]=='arrive' and r[2]=='valve_A')]
                    else:data['fit']['arcs_m']=[]
                    p.write_text(json.dumps(data))
                if broken in ('height','lidar','depth','rebound'):
                    file=f/('reference.csv' if broken=='rebound' else 'fusion.csv')
                    a=np.loadtxt(file,delimiter=',',skiprows=1)
                    if broken=='height':a[-1,3]=-.1
                    if broken=='lidar':a[:,6:9]=np.nan
                    if broken=='depth':a[:,9:11]=np.nan
                    if broken=='rebound':a[-10,3]=.4
                    np.savetxt(file,a,delimiter=',',header='synthetic negative control')
                self.assertEqual(audit(f)['passed'],broken=='intact')
if __name__=='__main__':unittest.main(verbosity=2)


