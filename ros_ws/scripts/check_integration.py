#!/usr/bin/env python3
"""Exercises only the local CottonSim ROS domain selected by env.sh. Moves the simulated car."""
import json,math,time
from collections import defaultdict
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu,NavSatFix,JointState,PointCloud2
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import SetBool,Trigger
from four_ws_msgs.msg import FourWsCommand

rclpy.init();node=rclpy.create_node('cotton_integration_check');last={};stamps=defaultdict(list);checks=[]
def collect(key,msg):
    last[key]=msg
    if hasattr(msg,'header'):stamps[key].append(msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9)
for key,typ,topic in [('imu',Imu,'/sim/imu/data_raw'),('front',NavSatFix,'/sim/rtk/front/fix'),('rear',NavSatFix,'/sim/rtk/rear/fix'),('joints',JointState,'/joint_states'),('odom',Odometry,'/sim/ground_truth/odom'),('lidar',PointCloud2,'/sim/lidar/points')]:node.create_subscription(typ,topic,lambda m,k=key:collect(k,m),qos_profile_sensor_data)
node.create_subscription(String,'/sim/status',lambda m:last.update(status=json.loads(m.data)),1)
node.create_subscription(String,'/sim/command_status',lambda m:last.update(ack=json.loads(m.data)),1)
pub=node.create_publisher(Twist,'/sim/cmd_vel',1);wheels=node.create_publisher(FourWsCommand,'/four_ws_joint_commands',1)
def spin(seconds):
    end=time.monotonic()+seconds
    while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.005)
def service(name,value=None):
    typ=Trigger if value is None else SetBool;client=node.create_client(typ,name)
    assert client.wait_for_service(timeout_sec=3),name
    req=typ.Request()
    if value is not None:req.data=value
    f=client.call_async(req);rclpy.spin_until_future_complete(node,f,timeout_sec=3)
    assert f.done() and f.result().success,(name,f.result());node.destroy_client(client);spin(.15)
def drive(seconds,x=0.,y=0.,w=0.):
    m=Twist();m.linear.x=float(x);m.linear.y=float(y);m.angular.z=float(w)
    end=time.monotonic()+seconds
    while time.monotonic()<end:pub.publish(m);spin(.04)
def ok(name):checks.append(name);print('PASS',name,flush=True)
def position():return last['odom'].pose.pose.position
def heading():
    q=last['odom'].pose.pose.orientation;return math.atan2(2*q.w*q.z,1-2*q.z*q.z)
try:
    spin(3)
    assert all(k in last for k in ['imu','front','rear','joints','odom','lidar','status']),last.keys()
    assert abs(time.time()-stamps['imu'][-1])<.3;assert last['imu'].orientation_covariance[0]==-1
    assert abs(last['imu'].linear_acceleration.z-9.80665)<1e-6;assert abs(last['front'].altitude-5.03)<.01;assert last['front'].latitude>last['rear'].latitude
    assert abs(last['front'].longitude-119.23123)<1e-6;assert last['lidar'].point_step==24;assert len(last['lidar'].data)==24*last['lidar'].width
    assert '/clock' not in dict(node.get_topic_names_and_types());ok('system stamps, stationary IMU, RTK origin/height/baseline, binary LiDAR and no /clock')
    rates={k:(len(v)-1)/(v[-1]-v[0]) for k,v in stamps.items() if len(v)>1}
    assert 90<rates['imu']<110,rates;assert 8<rates['front']<12,rates
    ok('measured IMU 100 Hz and RTK 10 Hz')
    service('/sim/ros_control',True);assert last['status']['owner']=='ros';service('/sim/reset')
    p=position();x,y=p.x,p.y;drive(2,x=1);assert position().y>y+.5;assert abs(position().x-x)<.1;ok('ROS cmd_vel forward moves shared vehicle north')
    spin(.9);assert max(abs(v) for v in last['joints'].velocity[4:])<1e-5;ok('command timeout stops all wheels')
    service('/sim/reset');drive(3.5,y=1);assert position().x<-.3;ok('left crab moves west after steering alignment')
    service('/sim/reset');drive(3,w=.5);assert abs(heading()-math.pi/2)>.2;assert math.hypot(position().x,position().y)<.2;ok('in-place turn keeps center stable')
    service('/sim/emergency_stop');drive(.5,x=1);assert last['status']['estop'];assert max(abs(v) for v in last['joints'].velocity[4:])<1e-5;ok('emergency stop stays latched under new ROS commands')
    service('/sim/clear_emergency');service('/sim/reset')
    m=FourWsCommand();m.steering_angles=[0.]*4;m.wheel_velocities=[1.,0.,0.,0.]
    for _ in range(20):wheels.publish(m);spin(.04)
    v=last['joints'].velocity;assert v[4]>.5 and all(abs(a)<1e-5 for a in v[5:]);ok('FourWsCommand independently drives FL without right-wheel inversion')
    spin(.9);service('/sim/pause',True);before=len(stamps['imu']);spin(.4);assert len(stamps['imu'])==before;ok('pause stops measurements, system time continues')
    service('/sim/pause',False);spin(.2);assert abs(time.time()-stamps['imu'][-1])<.3
    service('/sim/reset');service('/sim/ros_control',False)
    report={'checks':checks,'rates_hz':rates,'status':last['status']}
    Path('simworld/outputs/linux/ros-integration.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
finally:node.destroy_node();rclpy.try_shutdown()
