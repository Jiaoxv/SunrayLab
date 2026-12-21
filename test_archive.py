"""Regression tests for the archived data. Run with python test_archive.py."""
import json,unittest,tempfile,shutil,csv
from pathlib import Path
import audit_run,audit_rig
base=Path(__file__).resolve().parent
root=base/'results/trial-SJmvN3qj'
class Archive(unittest.TestCase):
    def setUp(self):
        tmp=tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.d=Path(tmp.name)/'surprise'
        shutil.copytree(root/'surprise',self.d)
    def test_good(self):
        self.assertEqual(audit_run.audit(self.d)['arrivals'],8)
        self.assertEqual(audit_run.audit(root/'static')['cloud_frames'],78)
        self.assertEqual(audit_rig.audit(base/'inspect/resume-5HTClCTM')['splines'],1)
    def change(self,name,edit,reason):
        p=self.d/name
        with p.open(newline='') as f:rows=list(csv.reader(f))
        edit(rows)
        with p.open('w',newline='') as f:csv.writer(f).writerows(rows)
        with self.assertRaisesRegex(ValueError,reason):audit_run.audit(self.d)
    def test_clock_gap(self):
        self.change('physics.csv',lambda rows:rows.pop(100),'clock')
    def test_collision(self):
        def hit(rows):rows[472][1:3]=['3.3','1.5']
        self.change('physics.csv',hit,'clearance')
    def test_missing_cloud(self):
        self.change('rays.csv',lambda rows:rows.pop(3),'point cloud')
    def test_bad_stamp(self):
        def skew(rows):rows[1][0]=str(int(rows[1][0])+500)
        self.change('tracks.csv',skew,'frame stamps')
    def test_missing_plan(self):
        p=self.d/'events.json'
        r=json.loads(p.read_text())
        p.write_text(json.dumps([e for e in r if e[:2]!=[9.,'plan']]))
        with self.assertRaisesRegex(ValueError,'replan'):audit_run.audit(self.d)
    def test_extra_source(self):
        p=self.d/'final_fit.json'
        d=json.loads(p.read_text());d['arcs_m'].append(5.1)
        p.write_text(json.dumps(d))
        with self.assertRaisesRegex(ValueError,'source matching'):audit_run.audit(self.d)
    def test_paired(self):
        for suffix in ['','_holdout']:
            def load(v):
                return json.loads((root/('gas_replay'+v+suffix+'.json')).read_text())
            a,b=load(''),load('_joint')
            self.assertEqual(len(a['cases']),120)
            self.assertEqual(len(b['cases']),120)
            for x,y in zip(a['cases'],b['cases']):
                for k in ('case','mode','seed','truth','wind','strength','tau'):self.assertEqual(x[k],y[k])
            for data in (a,b):
                for mode,stats in data['summary'].items():
                    rows=[r for r in data['cases'] if r['mode']==mode]
                    self.assertEqual(len(rows),40)
                    for key in ('tp','fp','fn'):self.assertEqual(sum(r[key] for r in rows),stats[key])
                    self.assertEqual(sum(r['fp']==r['fn']==0 for r in rows),stats['perfect'])
if __name__=='__main__':unittest.main(verbosity=2)
