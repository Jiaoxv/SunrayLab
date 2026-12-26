"""Synthetic component classification benchmark. No real defect annotations."""
import sys,json,base64
from pathlib import Path
sys.path.append('/usr/lib/python3/dist-packages')
import cv2 as cv
import numpy as np
names=['正常外观','锈蚀斑块','表面裂纹','阀轮缺口']

def patch(rng,label):
    y,x=np.indices((48,80))
    im=np.empty((48,80,3),float)
    im[:]=rng.uniform(60,160,3)
    im+=rng.normal(0,8,im.shape)
    cy=rng.integers(20,29);r=rng.integers(6,10)
    metal=np.array([235.,139.,30.])*rng.uniform(.75,1.1)
    f=abs(y-cy)<=r
    im[f]=metal*(.88+.12*np.cos((y[f]-cy)*.35))[:,None]
    cx=int(rng.integers(22,58));cy=int(cy)
    valve=label==3 or (label==0 and rng.random()<.55)
    if valve:
        for a in range(0,360,90):
            rad=np.deg2rad(a)
            cv.line(im,(cx,cy),(cx+round(14*np.cos(rad)),cy+round(14*np.sin(rad))),(205,48,34),2)
        start=int(rng.integers(360))
        cv.ellipse(im,(cx,cy),(14,14),start,0,360 if label==0 else int(rng.integers(210,310)),(205,48,34),3)
    if label==1:
        field=cv.resize(rng.normal(size=(12,20)),(80,48))
        m=f&(((x-cx)/rng.uniform(7,16))**2+((y-cy)/r)**2+field*.55<.9)
        im[m]=np.clip(rng.normal([127,62,31],21,(m.sum(),3)),0,255)
    if label==2:
        pts=[(cx+int(rng.integers(-4,5)),j) for j in range(cy-r,cy+r,3)]
        cv.polylines(im,[np.int32(pts)],False,(41,33,25),int(rng.integers(1,3)))
    im=cv.warpAffine(im,cv.getRotationMatrix2D((40,24),rng.uniform(-18,18),1),(80,48),borderMode=cv.BORDER_REFLECT)
    im=cv.GaussianBlur(im,(3,3),rng.uniform(.3,1.3))*rng.uniform(.68,1.18)
    return np.clip(im+rng.normal(0,5,im.shape),0,255).astype('uint8')

def features(im):
    im=cv.resize(im,(80,48))
    gray=cv.cvtColor(im,cv.COLOR_RGB2GRAY)
    hsv=cv.cvtColor(im,cv.COLOR_RGB2HSV)
    hist=cv.calcHist([hsv],[0,1],None,[18,5],[0,180,0,256])
    # Central dark discontinuities and wheel rim continuity.
    red=(hsv[:,:,1]>145)&((hsv[:,:,0]<7)|(hsv[:,:,0]>173))
    stats=[red.sum()/1000.]
    yy,xx=np.where(red)
    if len(xx)>40:
        mx,my=(xx.min()+xx.max())/2,(yy.min()+yy.max())/2
        rad=np.hypot(xx-mx,yy-my)
        angle=np.arctan2(yy-my,xx-mx)
        bins=np.histogram(angle[rad>11],np.linspace(-np.pi,np.pi,37))[0]
        stats.extend([np.mean(bins==0),np.std(bins),np.mean(bins)])
    else:stats.extend([0.]*3)
    for ratio in (.3,.45,.55,.65):
        a=gray[18:30,15:65]
        mask=a<np.percentile(a,85)*ratio
        stats.extend([mask.sum(),mask.sum(0).max(),mask.sum(1).max()])
    return np.r_[stats,hist.ravel()/gray.size,cv.resize(gray,(12,8),interpolation=cv.INTER_AREA).ravel()/255,
                  cv.resize(cv.Canny(gray,45,100),(12,8),interpolation=cv.INTER_AREA).ravel()/255].astype('f')

def predict(model,im):
    return int(model.predict(features(im)[None,:])[1][0,0])

def train(target):
    cv.setNumThreads(1);cv.setRNGSeed(173)
    gen=np.random.default_rng(407)
    labels=np.arange(1600,dtype='i')%4
    X=np.stack([features(patch(gen,k)) for k in labels])
    model=cv.ml.RTrees_create();model.setMaxDepth(15);model.setMinSampleCount(3)
    model.setTermCriteria((cv.TERM_CRITERIA_MAX_ITER,100,0.))
    model.train(X,cv.ml.ROW_SAMPLE,labels);model.save(str(target/'defect.xml'))
    model=cv.ml.RTrees_load(str(target/'defect.xml'))
    gen=np.random.default_rng(952)
    m=np.zeros((4,4),int);examples=[]
    for i in range(480):
        k=i%4;im=patch(gen,k);pred=predict(model,im);m[k,pred]+=1
        if i<8:
            img=base64.b64encode(cv.imencode('.png',im[:,:,::-1])[1]).decode()
            examples.append(dict(actual=names[k],predicted=names[pred],img=img))
    result=dict(names=names,matrix=m.tolist(),accuracy=m.trace()/m.sum(),examples=examples)
    (target/'defect.json').write_text(json.dumps(result,ensure_ascii=False))
    print(m,result['accuracy'])
if __name__=='__main__':train(Path(sys.argv[1]))
