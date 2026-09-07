import time,json
from pathlib import Path
from collections import defaultdict
import rclpy
from sensor_msgs.msg import Image,CameraInfo
from rclpy.qos import qos_profile_sensor_data
rclpy.init();n=rclpy.create_node('cotton_camera_check');samples=defaultdict(list);infos={}
def receive(i,m):
 assert m.encoding=='rgb8' and m.width==320 and m.height==180 and len(m.data)==320*180*3
 assert m.header.frame_id==f'camera_{i}_optical'
 assert max(m.data)>min(m.data),'camera pixels are blank'
 samples[i].append({'stamp':m.header.stamp.sec+m.header.stamp.nanosec/1e9,'received':time.time()})
for i in ['front','rear','left','right']:
 n.create_subscription(Image,f'/sim/camera/{i}/image_raw',lambda m,i=i:receive(i,m),qos_profile_sensor_data)
 n.create_subscription(CameraInfo,f'/sim/camera/{i}/camera_info',lambda m,i=i:infos.update({i:m}),qos_profile_sensor_data)
end=time.monotonic()+50
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
report={i:{'count':len(samples[i]),'rate_hz':(len(samples[i])-1)/(samples[i][-1]['stamp']-samples[i][0]['stamp']) if len(samples[i])>1 else 0.,'delay':sum(x['received']-x['stamp'] for x in samples[i])/max(1,len(samples[i]))} for i in ['front','rear','left','right']}
print(json.dumps(report,indent=2));Path('simworld/outputs/linux/ros-cameras.json').write_text(json.dumps(report,indent=2))
assert all(samples[i] and i in infos for i in report),'missing camera frames'
n.destroy_node();rclpy.try_shutdown()
