"""Robust rectilinear heading from long same-height RGB-D pipe chords."""
import numpy as np

def estimate(q,bias):
    if len(q)<45:return bias
    q=q[::max(1,len(q)//85)]
    i,j=np.triu_indices(len(q),1)
    x,y,z=(q[i]-q[j]).T
    ok=(abs(z)<.078)&(x*x+y*y>1.)
    a=np.arctan2(y[ok],x[ok])
    if len(a)<90:return bias
    d=(a+bias+np.pi/4)%(np.pi/2)-np.pi/4
    h,e=np.histogram(d,np.arange(-.31,.311,.012))
    mode=e[np.argmax(np.convolve(h,[1,1,1],mode='same'))]+.006
    v=d[abs(d-mode)<.027]
    if len(v)<max(65,.42*len(a)):return bias
    return bias-float(np.clip(.36*np.median(v),-.016,.016))
