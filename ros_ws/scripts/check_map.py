"""Live map/RTK/ICP/path acceptance. Starts no extra controller and resets the car."""
import json
import math
import time
from pathlib import Path as FilePath
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import PointCloud2
from geometry_msgs.msg import PoseStamped
from tf2_msgs.msg import TFMessage
from std_srvs.srv import Trigger, SetBool
rclpy.init();n=rclpy.create_node('cotton_map_check');seen={};counts={};parents=set();matched=[];truth={};rtks={}
def receive(key,msg):
 seen[key]=msg;counts[key]=counts.get(key,0)+1
 if key=='truth':
  truth[(msg.header.stamp.sec,msg.header.stamp.nanosec)]=msg
  if len(truth)>1000:truth.pop(next(iter(truth)))
 if key=='rtk':
  rtks[(msg.header.stamp.sec,msg.header.stamp.nanosec)]=msg
  t=truth.get((msg.header.stamp.sec,msg.header.stamp.nanosec))
  if t:
   a=msg.pose.pose.position;b=t.pose.pose.position
   matched.append(math.dist((a.x,a.y,a.z),(b.x,b.y,b.z)))
for key,topic in [('truth','/sim/ground_truth/odom'),('rtk','/sim/rtk/odom'),('slam','/sim/slam/odom')]:
 n.create_subscription(Odometry,topic,lambda m,k=key:receive(k,m),qos_profile_sensor_data)
for key,topic in [('registered','/sim/slam/registered_points'),('map','/sim/slam/local_map')]:
 n.create_subscription(PointCloud2,topic,lambda m,k=key:receive(k,m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL) if key=='map' else qos_profile_sensor_data)
n.create_subscription(TFMessage,'/tf',lambda m:parents.update(t.header.frame_id for t in m.transforms if t.child_frame_id=='base_link'),qos_profile_sensor_data)
request=n.create_publisher(Path,'/test_c/click_path_request',10)
def spin(seconds):
 end=time.monotonic()+seconds
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.01)
def service(name,cls,value=None):
 c=n.create_client(cls,name);assert c.wait_for_service(timeout_sec=3),name
 req=cls.Request()
 if value is not None:req.data=value
 f=c.call_async(req);rclpy.spin_until_future_complete(n,f,timeout_sec=3)
 assert f.result() and f.result().success,name
 n.destroy_client(c);spin(.3)
def publish(points):
 msg=Path();msg.header.frame_id='map';msg.header.stamp=n.get_clock().now().to_msg()
 for a,b in zip(points,points[1:]):
  steps=max(1,math.ceil(math.dist(a,b)/.2))
  for i in range(steps):
   p=PoseStamped();p.header=msg.header;p.pose.position.x=float(a[0]+(b[0]-a[0])*i/steps);p.pose.position.y=float(a[1]+(b[1]-a[1])*i/steps);p.pose.orientation.w=1.;msg.poses.append(p)
 p=PoseStamped();p.header=msg.header;p.pose.position.x=float(points[-1][0]);p.pose.position.y=float(points[-1][1]);p.pose.orientation.w=1.;msg.poses.append(p)
 request.publish(msg)
try:
 service('/sim/path/clear',Trigger);service('/sim/ros_control',SetBool,True);service('/sim/reset',Trigger);service('/sim/ros_control',SetBool,False)
 spin(3)
 p=seen['rtk'].pose.pose.position
 assert math.dist((p.x,p.y,p.z),(0,0,0))<1.e-5,(p.x,p.y,p.z)
 for k in ('rtk','slam','registered','map'):assert seen[k].header.frame_id=='map',k
 assert parents=={'map'},parents
 assert seen['map'].width>500,seen['map'].width
 before=counts.copy();spin(3);rates={k:round((counts[k]-before.get(k,0))/3,2) for k in counts}
 assert rates['rtk']>8 and rates['slam']>7,rates
 publish([(0,0),(0,2.5),(1.5,2.5)])
 spin(22)
 p=seen['rtk'].pose.pose.position;error=math.hypot(p.x-1.5,p.y-2.5)
 assert error<.3,(p.x,p.y,error)
 # Sensor schedules may be offset by 10 ms. Compare at RTK measurement time.
 samples=sorted((sec+ns*1.e-9,m) for (sec,ns),m in truth.items())
 for (sec,ns),m in rtks.items():
  target=sec+ns*1.e-9
  for (ta,a),(tb,b) in zip(samples,samples[1:]):
   if ta<=target<=tb and 0<tb-ta<.04:
    a=a.pose.pose.position;b=b.pose.pose.position;p=m.pose.pose.position
    if math.dist((a.x,a.y,a.z),(b.x,b.y,b.z))>.1:break
    f=(target-ta)/(tb-ta)
    matched.append(math.dist((p.x,p.y,p.z),(a.x+(b.x-a.x)*f,a.y+(b.y-a.y)*f,a.z+(b.z-a.z)*f)))
    break
 assert matched and max(matched)<.005,max(matched,default=-1)
 result={'ratesHz':rates,'goalErrorM':error,'rtkTruthMaxErrorM':max(matched),'mapPoints':seen['map'].width,'baseLinkParents':list(parents),'frames':'map'}
 FilePath('simworld/outputs/linux/ros-map.json').write_text(json.dumps(result,indent=2))
 print('PASS map RTK, ICP registered/local map, single TF parent and corner path',json.dumps(result))
finally:
 service('/sim/path/clear',Trigger);service('/sim/ros_control',SetBool,True);service('/sim/reset',Trigger);service('/sim/ros_control',SetBool,False)
 n.destroy_node();rclpy.try_shutdown()
