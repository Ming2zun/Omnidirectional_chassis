"""Live segmentation, accumulation, movement, reset and RViz display checks."""
import json,time,math
from pathlib import Path
import numpy as np
import yaml
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool,Trigger
from cotton_sim_bridge.segmented_cloud import xyz_from_cloud
rclpy.init();n=rclpy.create_node('check_segmentation');seen={};received=[];empties=0

def filtered(m):
 global empties
 seen['filtered']=m
 if m.width:received.append(time.monotonic())
 else:empties+=1
n.create_subscription(PointCloud2,'/sim/segmentation/accumulated_points',filtered,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
n.create_subscription(PointCloud2,'/sim/slam/registered_points',lambda m:seen.update(raw=m),qos_profile_sensor_data)
n.create_subscription(Odometry,'/sim/localization/odom',lambda m:seen.update(odom=m),qos_profile_sensor_data)
pub=n.create_publisher(Twist,'/sim/cmd_vel',1)
def spin(t):
 end=time.monotonic()+t
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.01)
def service(name,cls,value=None):
 c=n.create_client(cls,name);assert c.wait_for_service(timeout_sec=3)
 req=cls.Request()
 if value is not None:req.data=value
 f=c.call_async(req);rclpy.spin_until_future_complete(n,f,timeout_sec=3)
 assert f.result() and f.result().success
 n.destroy_client(c);spin(.2)
try:
 spin(4)
 a=xyz_from_cloud(seen['raw']);b=xyz_from_cloud(seen['filtered'])
 assert len(b)>100 and float(b[:,2].min())>=.15
 original_min=float(a[:,2].min());initial_count=len(b)
 assert original_min<.001
 service('/sim/ros_control',SetBool,True)
 start=seen['odom'].pose.pose.position
 for _ in range(70):
  cmd=Twist();cmd.linear.x=1.;pub.publish(cmd);spin(.05)
 pub.publish(Twist());spin(1.5)
 p=seen['odom'].pose.pose.position
 assert math.dist((p.x,p.y),(start.x,start.y))>1.
 b=xyz_from_cloud(seen['filtered']);distance=np.linalg.norm(b[:,:2]-[p.x,p.y],axis=1)
 assert float(b[:,2].min())>=.15 and float(distance.max())<=80.001
 assert len(b)>initial_count,(len(b),initial_count)
 rate=(len(received)-1)/(received[-1]-received[0]);assert .7<rate<1.3,rate
 cfg=yaml.safe_load(Path('ros_ws/src/cotton_sim_bridge/rviz/cotton.rviz').read_text())
 active=[d['Topic']['Value'] for d in cfg['Visualization Manager']['Displays'] if d['Class']=='rviz_default_plugins/PointCloud2' and d['Enabled']]
 assert active==['/sim/segmentation/accumulated_points'],active
 result={'rawMinZ':original_min,'filteredMinZ':float(b[:,2].min()),'initialFilteredPoints':initial_count,'accumulatedAfterMotion':len(b),'maxHorizontalDistanceM':float(distance.max()),'publishHz':rate,'rvizActiveClouds':active}
 before=empties;service('/sim/reset',Trigger);spin(.4);assert empties>before
 result['resetCleared']=True
 Path('simworld/outputs/linux/ros-segmentation.json').write_text(json.dumps(result,indent=2))
 print('PASS',json.dumps(result))
finally:
 service('/sim/ros_control',SetBool,True);service('/sim/reset',Trigger);service('/sim/ros_control',SetBool,False)
 n.destroy_node();rclpy.try_shutdown()
