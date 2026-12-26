import xml.etree.ElementTree as E,os
from pathlib import Path
w=E.parse('residential.world')
craft=E.parse('sunray.world').find(".//model[@name='uav1']")
craft.find('pose').text='-3.2 -6.3 .18 0 0 0'
d=next((Path(os.environ['MODEL_ROOT'])/'sensor_models/D435i').glob('*.sdf'))
cam=E.parse(d).find(".//sensor[@name='depth']")
cam.set('name','inspection_depth')
E.SubElement(cam,'pose').text='.13 0 .06 0 0 0'
for key,value in [('camera/image/width','320'),('camera/image/height','240'),('camera/clip/far','12'),('update_rate','12'),('always_on','true')]:
    x=cam.find(key)
    if x is None:x=E.SubElement(cam,key)
    x.text=value
for p in cam.findall('plugin'):cam.remove(p)
cam.append(E.fromstring("""<plugin name="depth_ros" filename="libgazebo_ros_openni_kinect.so">
<robotNamespace>/</robotNamespace><cameraName>facade</cameraName><frameName>depth_optical</frameName>
<depthImageTopicName>depth</depthImageTopicName><pointCloudTopicName>points</pointCloudTopicName>
<depthImageCameraInfoTopicName>depth_info</depthImageCameraInfoTopicName><pointCloudCutoff>0.15</pointCloudCutoff>
</plugin>"""))
craft.find("link[@name='base_link']").append(cam)
w.find('world').append(craft)
w.write('sunray.world')


