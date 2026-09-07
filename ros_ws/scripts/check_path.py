import os,signal,subprocess,time,math
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path,Odometry
from std_srvs.srv import SetBool,Trigger
rclpy.init();n=rclpy.create_node('cotton_path_check');last={}
n.create_subscription(Odometry,'/sim/ground_truth/odom',lambda m:last.update(odom=m),qos_profile_sensor_data)
def spin(t):
 end=time.monotonic()+t
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.01)
def service(name,typ,value=None):
 c=n.create_client(typ,name);assert c.wait_for_service(timeout_sec=3)
 req=typ.Request()
 if value is not None:req.data=value
 f=c.call_async(req);rclpy.spin_until_future_complete(n,f,timeout_sec=3);assert f.result().success;n.destroy_client(c);spin(.2)
child=None
try:
 service('/sim/ros_control',SetBool,True);service('/sim/reset',Trigger)
 child=subprocess.Popen(['ros2','run','cotton_sim_bridge','path_follower','--ros-args','-p','frame_id:=sim_world','-r','/sim/localization/odom:=/sim/ground_truth/odom'],start_new_session=True)
 pub=n.create_publisher(Path,'/sim/path',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL));spin(1)
 path=Path();path.header.frame_id='sim_world'
 for y in [0.,.5,1.,1.5]:
  p=PoseStamped();p.header.frame_id='sim_world';p.pose.position.y=y;p.pose.orientation.w=1.;path.poses.append(p)
 pub.publish(path);spin(8)
 p=last['odom'].pose.pose.position
 assert math.hypot(p.x,p.y-1.5)<.25,(p.x,p.y)
 assert abs(last['odom'].twist.twist.linear.x)<.05
 print('PASS optional path follower reaches 1.5 m north goal and stops',p.x,p.y)
finally:
 if child is not None:
  os.killpg(child.pid,signal.SIGINT);child.wait(timeout=5)
 service('/sim/reset',Trigger);service('/sim/ros_control',SetBool,False)
 n.destroy_node();rclpy.try_shutdown()
