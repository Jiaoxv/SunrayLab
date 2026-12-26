"""Synthetic drifting wind, sensor response and timestamped transport delay."""
import numpy as np
from scipy.ndimage import gaussian_filter1d,median_filter

def simulate(scene,t,p,truth,rng):
    from gas import sensor,source
    from joint_fit import changing_wind
    u=t-t[0]
    phase=rng.uniform(0,2*np.pi,3)
    wind=np.c_[-.52+.065*np.sin(.52*u+phase[0])+.027*np.cos(1.63*u),
                 .092*np.sin(.48*u+phase[1])+.037*np.cos(1.37*u+phase[2])]
    wind+=gaussian_filter1d(rng.normal(0,.018,wind.shape),2,axis=0)
    measured=wind+rng.normal(0,.013,wind.shape)
    signal=changing_wind(p,source(scene,truth),wind,scene.c)@rng.uniform(1.15,1.75,len(truth))
    tau=rng.uniform(.24,.48)
    delay=rng.uniform(.12,.32)
    sample=sensor(t,signal,tau)+scene.c['background']+rng.normal(0,.012,len(t))
    sample+=.004*np.sin(.33*u)
    sample[::61]+=rng.normal(0,.045,len(sample[::61]))
    received=t+delay+rng.uniform(-.018,.018,len(t))
    return measured,sample,received,dict(tau_s=tau,delay_s=delay)

def invert(scene,t,p,measured,y,received,correct=True):
    from joint_fit import estimate
    if np.any(np.diff(t)<=0) or np.any(received<t):raise ValueError('invalid clocks')
    def at(values):
        return np.stack([np.interp(received,t,a) for a in values.T],1)
    if correct:
        # Gas packets carry acquisition time. Remove isolated impulses only.
        local=median_filter(y,3,mode='nearest')
        z=np.where(abs(y-local)>.048,local,y)
        w=gaussian_filter1d(measured,1.55,axis=0)
        return estimate(scene,t,p,z,[0],w,True,.003)
    return estimate(scene,received,at(p),y,[0],at(measured),True,.002)
