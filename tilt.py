"""Compare simulated returns at three mount angles, no flight. Requires the vendor plugin."""
from pathlib import Path
import os,sys,json,time,math
import xml.etree.ElementTree as ET
import numpy as np
angles=[0,45,90]
def world():
    tree=ET.parse('scanned.world')
    w=tree.find('world');w.remove(w.find("model[@name='patrol']"))
    for a in angles:
        model=ET.SubElement(w,'model',name='bench'+str(a))
        ET.SubElement(model,'static').text='true'
        ET.SubElement(model,'pose').text='0.536 -0.0155 1.175 0 0 0'
        body=ET.SubElement(model,'link',name='base_link')
        s=ET.parse(Path(os.environ['MODEL_ROOT'])/'sensor_models/livox_mid360/livox_mid360.sdf').find(".//sensor[@name='laser_livox']")
        s.find('pose').text='0 0 0 0 '+str(math.radians(a))+' 0'
        s.find('plugin/ros_topic').text='mount'+str(a)+'/cloud'
        body.append(s)
    tree.write('tilt.world',encoding='utf-8',xml_declaration=True)
def measure():
    import rospy
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs.point_cloud2 import read_points
    rospy.init_node('beam_test')
    result={a:[] for a in angles}
    pipe=np.array(json.loads(Path('scene.json').read_text())['pipe'])
    def collect(m,a):
        if len(result[a])>=20:return
        rad=math.radians(a);c=math.cos(rad);s=math.sin(rad)
        src=np.array(list(read_points(m,field_names=('x','y','z'),skip_nans=True))).reshape(-1,3)
        raw=src[(np.linalg.norm(src,axis=1)>.4)&(np.linalg.norm(src,axis=1)<8)]
        if not len(raw):return
        xyz=raw@np.array([[c,0,-s],[0,1,0],[s,0,c]])+[.536,-.0155,1.175]
        roi=xyz[(xyz[:,2]>.010)&(xyz[:,2]<.14)]
        d=np.full(len(roi),np.inf)
        for x,y in zip(pipe,pipe[1:]):
            v=y-x
            along=np.clip((roi[:,:2]-x)@v/(v@v),0,1)
            lateral=np.linalg.norm(roi[:,:2]-x-along[:,None]*v,axis=1)
            d=np.minimum(d,np.abs(np.hypot(lateral,roi[:,2]-.033)-.033))
        mask=d<.006
        if len(result[a])==0:np.savetxt('first_'+str(a)+'.csv',xyz,delimiter=',',header='x,y,z',comments='')
        result[a].append([len(raw),int(np.sum(abs(xyz[:,2])<.006)),len(roi),int(mask.sum())])
    subs={}
    start=time.monotonic()
    while time.monotonic()-start<35 and min(map(len,result.values()))<20:
        for name,kind in rospy.get_published_topics():
            for a in angles:
                if 'mount'+str(a)+'/cloud' in name and kind=='sensor_msgs/PointCloud2' and a not in subs:
                    subs[a]=rospy.Subscriber(name,PointCloud2,collect,callback_args=a,queue_size=1)
        time.sleep(.2)
    data=dict(columns=['valid','ground','height_band','near_pipe'],frames=result)
    Path('tilt.json').write_text(json.dumps(data,indent=2))
    for a,r in result.items():print('pitch',a,'frames',len(r),'mean',np.mean(r,0) if r else None)
    if min(map(len,result.values()))<20:sys.exit(2)
if __name__=='__main__':world() if sys.argv[1]=='world' else measure()
