"""Sliding scan-to-map registration across changes of viewing direction."""
from slam import *
import os
if os.getenv("CLOUD_NAV"):
    from floor_guard import floor as floor_plane
class LoopMapper:
    def __init__(self):
        self.p=np.zeros(3);self.base=None;self.t=None
        self.last_floor=-10;self.latest_wall=-10;self.wall=0;self.feature_wall=0
        self.loop_count=0;self.conf=0;self.frames=deque(maxlen=13)
        self.bank=[];self.snap_count=0;self.tree=None;self.last=None;self.home=None;self.bias=0.
    def step(self,t,scan,depth,quat,velocity,delay=0):
        dt=0 if self.t is None else min(.25,t-self.t)
        R=Rotation.from_quat(quat)
        v=np.clip(velocity,-1.6,1.6)
        guess=self.p+v*dt
        ground=floor_plane(R.apply(scan),guess[2] if self.t else None)
        if ground is not None:
            R=Rotation.from_rotvec([-ground[1],ground[0],0])*R
            guess[2]=-ground[2]
            self.last_floor=t
        elif self.t is None:return None
        if self.t is None:self.base=guess.copy();self.grid=pixels(*depth.shape)
        valid=np.isfinite(depth)&(depth>.25)&(depth<10)
        optical=self.grid[valid]*depth[valid,None]+EXTRINSIC
        yaw=R.as_euler('xyz')[2]
        axis=round(yaw/(np.pi/2))*np.pi/2
        turn=Rotation.from_euler('z',-axis)
        if abs(yaw-axis)<.14 and len(optical)>600:
            sample=turn.apply(R.apply(optical[::4]))
            plane=face_plane(sample[sample[:,2]+guess[2]>.24])
            if plane is not None:
                a=np.arctan(plane[0])
                if abs(a)<.018:self.bias+=.20*np.clip(a-self.bias,-.012,.012)
                else:self.bias*=.92
                self.latest_wall=t;self.wall=plane[2]
        if not os.getenv('BLIND_SEARCH'):R=Rotation.from_euler('z',self.bias)*R
        rays=R.apply(scan);cloud=R.apply(optical)+v*delay
        q=np.vstack((rays,cloud[::6]))
        q=voxel(q[(q[:,2]+guess[2]>.22)&(np.linalg.norm(q,axis=1)<9)],.075)
        def solve(tree,initial):
            pred=initial.copy()
            for gate in (.24,.15,.095):
                dist,j=tree.query(q+pred,distance_upper_bound=gate)
                ok=dist<gate
                if ok.sum()<40:return initial,0
                delta=tree.data[j[ok]]-q[ok]-pred
                corr=np.mean(delta[:,:2],axis=0)
                pred[:2]+=corr
                if np.linalg.norm(corr)<.001:break
            return pred,int(ok.sum())
        if self.tree is not None:
            fit,self.conf=solve(self.tree,guess)
            guess[:2]+=.78*np.clip(fit[:2]-guess[:2],-.055,.055)
        # Keep old local scans to constrain revisits, including reverse motion.
        if self.bank and len(q)>200:
            options=[(np.linalg.norm(guess-anchor),idx) for idx,(ts,anchor,angle,_) in enumerate(self.bank)
                     if t-ts>14 and np.cos(yaw-angle)>.97 and abs(guess[2]-anchor[2])<.8]
            if options:
                dist,idx=min(options)
                if dist<.72:
                    fit,n=solve(self.bank[idx][3],guess)
                    if n>max(160,.25*len(q)) and np.linalg.norm(fit-guess)<.16:
                        guess[:2]+=.32*np.clip(fit[:2]-guess[:2],-.045,.045)
                        self.snap_count+=1
        if self.home is not None and t>70 and np.linalg.norm(guess[:2])<1.35:
            fit,n=solve(self.home,guess)
            if n>100:
                guess[:2]+=.45*np.clip(fit[:2]-guess[:2],-.06,.06);self.loop_count+=1
        if len(q)>50 and (self.last is None or np.linalg.norm(self.last-guess)>.22 or abs(yaw-self.angle)>.27):
            if guess[2]>.85 and all(np.linalg.norm(guess-v[1])>.43 or np.cos(yaw-v[2])<.92 for v in self.bank):
                self.bank.append((t,guess.copy(),yaw,cKDTree(q+guess)))
            self.frames.append(q+guess);self.last=guess.copy();self.angle=yaw
            self.tree=cKDTree(voxel(np.vstack(self.frames),.055))
            if self.home is None and guess[2]>1.8:self.home=self.tree
        self.p=guess;self.t=t
        return guess.copy(),R,rays,cloud,valid
