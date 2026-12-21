"""Negative controls on disposable copies of the new SITL records."""
import shutil,sys,unittest,io,tempfile,contextlib,json
from pathlib import Path
from audit_fleet import audit
root=Path(__file__).resolve().parent/'results'
class Gates(unittest.TestCase):
    def test_buffer_recovery(self):
        import numpy as np
        from egress import safe_route
        from scene import clearance
        from planner import route
        x=np.loadtxt(root/'fleet-4Qp4NgWh'/'flight.csv',delimiter=',')[-1,1:3]
        obs=np.array([[1.75030816,.3750607,.15],[2.74930179,1.74977949,.15],
                      [3.29925696,1.50056942,.15],[4.25055735,.87469869,.15]])
        y=np.array([4.,1.5])
        with self.assertRaises(ValueError):route(x,y,obs,.25)
        path=safe_route(x,y,obs)
        self.assertGreater(clearance(np.vstack([x,*path]),obs,.15),0)
        self.assertGreater(clearance(np.array(path),obs,.25),-1e-8)
        with self.assertRaises(ValueError):safe_route(obs[2,:2],y,obs)
        for q in np.arange(24)*np.pi/12:
            start=.37*np.array([np.cos(q),np.sin(q)])
            post=np.array([[0.,0.,.15]])
            points=safe_route(start,np.array([1.,1.]),post)
            self.assertGreater(clearance(np.vstack([start,*points]),post,.15),.069)
    def test_archive(self):
        for name in ['fleet-OPJ92rq5','fleet-FRk4kUKe','fleet-WVJ9fzV4']:
            with self.subTest(name=name),contextlib.redirect_stdout(io.StringIO()):
                with tempfile.TemporaryDirectory() as d:
                    q=Path(d)/'copy'
                    shutil.copytree(root/name,q)
                    self.assertTrue(audit(q))
    def test_damage(self):
        for name in ['landing','missing_tracks','gas','missing_review','collision','ego']:
            with self.subTest(name=name),tempfile.TemporaryDirectory() as d,contextlib.redirect_stdout(io.StringIO()):
                q=Path(d)/'copy'
                shutil.copytree(root/'fleet-OPJ92rq5',q)
                if name=='landing':(q/'vehicle.log').write_text('')
                if name=='missing_tracks':(q/'tracks.csv').write_text('')
                if name=='gas':
                    p=q/'report.json';r=json.loads(p.read_text());r['fit']['arcs_m']=[]
                    p.write_text(json.dumps(r))
                if name=='missing_review':
                    p=q/'events.json';p.write_text(json.dumps([r for r in json.loads(p.read_text()) if r[1]!='arrive' or r[2]!=1]))
                if name in ['collision','ego']:
                    import numpy as np
                    p=q/'flight.csv';a=np.loadtxt(p,delimiter=',')
                    if name=='collision':a[50,1:3]=[1.75,.375]
                    else:a[:,10]=0
                    np.savetxt(p,a,delimiter=',',header='test')
                self.assertFalse(audit(q))
if __name__=='__main__':unittest.main()

