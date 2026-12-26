"""Only builds simulation fixtures and records their launch pad frames for display.
The robot is spawned facing +X, and receives no world pose or pad transforms.
"""
import xml.etree.ElementTree as ET
import math,sys,json
from pathlib import Path
pads={'west':(-3.2,-6.3,0.),'east':(24.68,6.3,math.pi),'north':(4.15,13.15,-math.pi/2)}
def arrange(side,output):
    world=ET.parse('sunray.world')
    x,y,yaw=pads[side]
    c=math.cos(yaw);s=math.sin(yaw)
    for obj in world.find('world'):
        if obj.tag not in ('model','include'):continue
        pose=obj.find('pose')
        if pose is None:pose=ET.SubElement(obj,'pose')
        a=list(map(float,(pose.text or '0 0 0 0 0 0').split()))
        if obj.get('name')=='uav1':
            a=[0,0,.18,0,0,0]
        else:
            dx,dy=a[0]-x,a[1]-y
            a[0],a[1]=dx*c+dy*s,dy*c-dx*s
            a[5]-=yaw
        pose.text=' '.join(map(str,a))
    world.write('sunray.world')
    (Path(output)/'pad.json').write_text(json.dumps(dict(side=side,origin=[x,y,0],yaw=yaw)))
if __name__=='__main__':arrange(sys.argv[1],sys.argv[2])
