"""Exercise the same ROS inputs emitted by RViz and assert motion and clear-stop."""
import time
import math
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PointStamped, PoseStamped
from nav_msgs.msg import Path, Odometry
from visualization_msgs.msg import MarkerArray
from std_srvs.srv import Trigger, SetBool
rclpy.init()
n = rclpy.create_node('cotton_rviz_path_check')
seen = {}
n.create_subscription(Odometry, '/sim/localization/odom', lambda m: seen.update(odom=m), qos_profile_sensor_data)
n.create_subscription(Path, '/sim/path', lambda m: seen.update(path=m), QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
n.create_subscription(MarkerArray, '/sim/vehicle_markers', lambda m: seen.update(markers=m), 10)
point = n.create_publisher(PointStamped, '/clicked_point', 10)
goal = n.create_publisher(PoseStamped, '/goal_pose', 10)
def spin(seconds):
    end = time.monotonic()+seconds
    while time.monotonic()<end: rclpy.spin_once(n, timeout_sec=.02)
def service(name, cls, value=None):
    client=n.create_client(cls,name)
    assert client.wait_for_service(timeout_sec=3),name
    req=cls.Request()
    if value is not None:req.data=value
    f=client.call_async(req)
    rclpy.spin_until_future_complete(n,f,timeout_sec=3)
    assert f.result() and f.result().success,name
    n.destroy_client(client)
    spin(.3)
try:
    service('/sim/path/clear',Trigger)
    service('/sim/ros_control',SetBool,True)
    service('/sim/reset',Trigger)
    service('/sim/ros_control',SetBool,False)
    spin(1)
    assert len(seen['markers'].markers)==16
    p=PointStamped();p.header.frame_id='map';p.point.y=.6
    point.publish(p);spin(.2)
    g=PoseStamped();g.header.frame_id='map';g.pose.position.y=1.5;g.pose.orientation.w=1.
    goal.publish(g);spin(9)
    assert len(seen['path'].poses)>5
    pos=seen['odom'].pose.pose.position
    assert math.hypot(pos.x,pos.y-1.5)<.25,(pos.x,pos.y)
    print('PASS RViz inputs → path → automatic ROS ownership → goal reached',pos.x,pos.y)
    g.pose.position.y=6.;goal.publish(g);spin(3)
    assert seen['odom'].twist.twist.linear.x>.1
    service('/sim/path/clear',Trigger);spin(2)
    assert not seen['path'].poses
    assert abs(seen['odom'].twist.twist.linear.x)<.03
    print('PASS clear path stops moving vehicle; 16 markers received')
finally:
    service('/sim/path/clear',Trigger)
    service('/sim/ros_control',SetBool,True)
    service('/sim/reset',Trigger)
    service('/sim/ros_control',SetBool,False)
    n.destroy_node();rclpy.try_shutdown()
