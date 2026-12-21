import unittest
from chain_route import follow,np
class DecisionTests(unittest.TestCase):
    def route(self,actions):
        calls=[]
        def scan(side):
            i=len(calls)
            calls.append(side)
            a=actions[i]
            return 1,dict(action=a,yaw=-i*np.pi/2,next_yaw=(-i+(1 if a=='left' else -1))*np.pi/2)
        history=[]
        result=follow(scan,lambda s,d,e,h:history.append(d),lambda s:history.append(s),lambda *a:None)
        return result,calls,history
    def test_early(self):
        self.assertEqual(self.route(['drop']),('return',['west'],[]))
    def test_partial(self):
        self.assertEqual(self.route(['right','drop'])[2],['north','west'])
    def test_unknown(self):
        for k in ('left','ambiguous'):
            self.assertEqual(self.route([k]),('hold',['west'],[]))
    def test_full(self):
        self.assertEqual(self.route(['right','right','drop'])[2],['north','east','north','west'])

class GapTests(unittest.TestCase):
    def test_ground(self):
        from chain_route import missing_base
        near=np.array([[2.,1.,.17],[2.,1.,.22]])
        self.assertTrue(missing_base([near]*2,[2,1,2.5]))
        self.assertTrue(missing_base([near]*4,[2,1.3,2.5]))
        self.assertFalse(missing_base([near]*3,[2,1,2.5]))
    def test_no_world(self):
        from pathlib import Path
        for name in ('topology.py','chain_route.py','exploration_task.py'):
            for token in ('layout.json','model_states','reference.csv','pad.json','expected_y'):
                self.assertNotIn(token,Path(name).read_text())

class ProofTests(unittest.TestCase):
    def proof(self,yaw=-90,frames=(1000,2000,3000,6000,7000,8000)):
        from chain_audit import check
        h=dict(votes=[1,2,3],action='right',t=3,point=[0,3,2],next_yaw=-np.pi/2)
        b=dict(votes=[6,7,8],action='drop',t=8,point=[3,3,2],next_yaw=None)
        records=[(3,'frontier',h),(4,'route',dict(h,side='west',target='north')),
            (4.5,'elbow',{}),(5,'turn',-np.pi/2),(8,'frontier',b),
            (9,'route',dict(b,side='north',target='return')),(10,'turn',0)]
        return check([[t,k,r,[]] for t,k,r in records],[dict(t=5,label=-np.pi/2,yaw_deg=yaw)],
            [dict(z,kind=z['action']) for z in [h,b]],set(frames))['route_verified']
    def test_matching(self):self.assertTrue(self.proof())
    def test_unexecuted(self):self.assertFalse(self.proof(90))
    def test_lost_frame(self):self.assertFalse(self.proof(frames=[2000,3000,6000,7000,8000]))

class TaskIntegration(unittest.TestCase):
    def test_globals(self):
        import builtins,symtable
        from pathlib import Path
        top=symtable.symtable(Path('exploration_task.py').read_text(),'exploration_task.py','exec')
        scope=set(dir(builtins))|{s.get_name() for s in top.get_symbols() if s.is_assigned() or s.is_imported()}
        def walk(table):
            for s in table.get_symbols():
                if s.is_global() and s.is_referenced():self.assertIn(s.get_name(),scope)
            for sub in table.get_children():walk(sub)
        walk(top)
    def test_frame_reader(self):
        from chain_route import base_gap
        import tempfile
        from pathlib import Path
        with tempfile.TemporaryDirectory() as name:
            root=Path(name)
            for k in range(3):
                np.savez(root/('frame_%08d.npz'%k),depth=np.ones((4,4)),t=k,td=k,
                    rgb=np.tile([200,100,10],(4,4,1)),p=np.zeros(3),velocity=np.zeros(3),
                    rotation=[0.,0.,0.,1.])
            self.assertTrue(base_gap(root,[20.,20.,2.]))
