"""Prepare a moved, paused ROS vehicle for simworld/scripts/check-browser-sync.mjs ros."""
import json,time
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool
rclpy.init();n=rclpy.create_node('check_late_browser');seen={}
n.create_subscription(Odometry,'/sim/ground_truth/odom',lambda m:seen.update(odom=m),qos_profile_sensor_data)
p=n.create_publisher(Twist,'/sim/cmd_vel',1)
def spin(t):
 end=time.monotonic()+t
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.01)
def service(name,value):
 c=n.create_client(SetBool,name);assert c.wait_for_service(timeout_sec=5)
 q=SetBool.Request();q.data=value;f=c.call_async(q);rclpy.spin_until_future_complete(n,f,timeout_sec=3);assert f.result().success
service('/sim/ros_control',True)
service('/sim/pause',False)
spin(.4)
q=Twist();q.linear.x=1.
for _ in range(45):p.publish(q);spin(.1)
p.publish(Twist());spin(1)
service('/sim/pause',True);spin(.3)
m=seen['odom'];result={'x':m.pose.pose.position.x,'y':m.pose.pose.position.y}
assert result['y']>2,result
open('/tmp/late-browser-pose.json','w').write(json.dumps(result));print(result)
n.destroy_node();rclpy.shutdown()
