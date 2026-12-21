"""Offline fixture check only. No ROS, flight control or gas classification."""
import csv, json, sys, math
from bisect import bisect_left
from pathlib import Path
import numpy as np

def fit(path):
    with open(path,encoding="ascii") as f:
        for line in f:
            if line.strip()=="DATA ascii": break
        else: raise ValueError("ASCII PCD required")
        xyz=np.loadtxt(f)
    # Fixture-specific isolation: remove floor and far wall, then robust circle fit.
    p=xyz[np.isfinite(xyz).all(1)&(xyz[:,2]>.06)&(xyz[:,0]<5.94)]
    if len(p)<50: raise ValueError("insufficient points")
    c=p.mean(0)
    _,basis=np.linalg.eigh(np.cov((p-c).T))
    u=basis[:,2]
    if u[0]<0:u=-u
    xy=(p-c)@basis[:,:2]
    keep=np.ones(len(p),bool)
    for _ in range(4):
        q=xy[keep]
        a,b,d=np.linalg.lstsq(np.c_[2*q,np.ones(len(q))],(q*q).sum(1),rcond=None)[0]
        r=math.sqrt(d+a*a+b*b)
        err=np.linalg.norm(xy-[a,b],axis=1)-r
        keep=abs(err)<.008
    ref=np.array([1,.05,-.02])
    angle=np.degrees(np.arccos(np.clip(abs(u@ref)/np.linalg.norm(ref),0,1)))
    return dict(points=len(xyz),roi=len(p),inliers=int(keep.sum()),radius_mm=r*1000,
                radius_error_mm=abs(r*1000-33),angle_error_deg=angle,
                rms_mm=np.sqrt(np.mean(err[keep]**2))*1000)

def read(path,header):
    with open(path,newline="",encoding="utf-8-sig") as f:
        reader=csv.DictReader(f)
        if reader.fieldnames!=header.split(","):raise ValueError("schema: "+str(path))
        rows=list(reader)
    if not rows or any(None in r or None in r.values() for r in rows):raise ValueError("empty or malformed CSV")
    return rows

def align(track_path,gas_path,out,limit_ms=50):
    if limit_ms<0: raise ValueError("negative time limit")
    tracks=read(track_path,"t_ns,frame,id,observed,x,y,z,ux,uy,uz,r_m,length_m")
    gas=read(gas_path,"t_ns,value,unit")
    times=[int(g["t_ns"]) for g in gas]
    if times[0]<0 or any(a>=b for a,b in zip(times,times[1:])):raise ValueError("gas clock")
    if any(not math.isfinite(float(g["value"])) or not g["unit"] or g["unit"]!=gas[0]["unit"] for g in gas):
        raise ValueError("invalid gas or mixed units")
    prev=-1
    seen=set()
    counts=dict(frames=0,empty=0,held=0,matched=0,late=0)
    data=[]
    for row in tracks:
        t=int(row["t_ns"]);i=int(row["id"])
        if t<0 or t<prev or not row["frame"] or row["frame"]!=tracks[0]["frame"]:raise ValueError("track clock/frame")
        if t!=prev:
            seen.clear();counts["frames"]+=1
        if i in seen or -1 in seen or (i==-1 and seen) or row["observed"] not in ("0","1"):raise ValueError("track state")
        prev=t;seen.add(i)
        if i==-1 and row["observed"]=="0":
            counts["empty"]+=1;continue
        geom=[float(row[k]) for k in ("x","y","z","ux","uy","uz","r_m","length_m")]
        if i<1 or not all(map(math.isfinite,geom)) or min(geom[-2:])<=0 or abs(sum(v*v for v in geom[3:6])-1)>.01:
            raise ValueError("geometry")
        if row["observed"]=="0":
            counts["held"]+=1;continue
        j=bisect_left(times,t)
        j=min((k for k in (j-1,j) if 0<=k<len(times)),key=lambda k:abs(times[k]-t))
        delta=times[j]-t
        if abs(delta)>limit_ms*1000000:
            counts["late"]+=1;continue
        counts["matched"]+=1
        data.append([*row.values(),times[j],delta/1e6,gas[j]["value"],gas[j]["unit"]])
    with open(out,"x",newline="",encoding="utf8") as f:
        w=csv.writer(f);w.writerow([*tracks[0],"gas_ns","dt_ms","value","unit"]);w.writerows(data)
    return counts

if __name__=="__main__":
    if len(sys.argv)>1:
        print(align(*sys.argv[1:4],int(sys.argv[4]) if len(sys.argv)>4 else 50))
    else:
        from tempfile import TemporaryDirectory
        with TemporaryDirectory() as tmp:
            result=align("tracks.csv","gas_demo.csv",Path(tmp)/"aligned.csv")
            assert result==dict(frames=6,empty=3,held=1,matched=4,late=1)
            assert align("tracks.csv","gas_demo.csv",Path(tmp)/"tight.csv",0)["matched"]==0
        stats=fit("demo/synthetic_pipe_room.pcd")
        print(json.dumps(dict(fixture=stats,sync=result),indent=2))
        assert stats["radius_error_mm"]<1 and stats["angle_error_deg"]<.5
