"""Dual RTK navigation pose. No ground-truth subscription or startup origin averaging."""
import json
import math
import signal
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import TransformStamped, PoseStamped
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from .geodesy import enu, antenna_pose


class RtkOdometry(Node):
    def __init__(self):
        super().__init__('cotton_rtk_odometry')
        self.config = None
        self.pending = {}
        self.previous = None
        self.reset = None
        self.pub = self.create_publisher(Odometry, '/sim/rtk/odom', 10)
        self.local = self.create_publisher(Odometry, '/sim/localization/odom', 10)
        self.path_pub = self.create_publisher(Path, '/sim/rtk/path', 1)
        self.track = Path(); self.track.header.frame_id = 'map'
        self.tf = TransformBroadcaster(self)
        self.static = StaticTransformBroadcaster(self)
        world = TransformStamped(); world.header.frame_id = 'map'; world.child_frame_id = 'sim_world'; world.transform.rotation.w = 1.
        self.static.sendTransform(world)
        self.create_subscription(String, '/sim/config', self.configure, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, '/sim/status', self.status, 10)
        for name in ('front', 'rear'):
            self.create_subscription(NavSatFix, '/sim/rtk/'+name+'/fix', lambda m, key=name: self.fix(key, m), qos_profile_sensor_data)

    def configure(self, msg):
        config = json.loads(msg.data)
        if self.config and config['session'] != self.config['session']:
            self.pending.clear(); self.previous = None; self.track.poses.clear()
        self.config = config

    def status(self, msg):
        reset = json.loads(msg.data).get('resetId')
        if self.reset != reset:
            self.pending.clear(); self.previous = None; self.track.poses.clear()
        self.reset = reset

    def fix(self, name, msg):
        if not self.config or msg.status.status < 0 or not all(map(math.isfinite, (msg.latitude, msg.longitude, msg.altitude))):
            return
        if abs(msg.latitude) > 90 or abs(msg.longitude) > 180:
            return
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        if stamp <= 0 or abs(self.get_clock().now().nanoseconds-stamp) > 500_000_000:
            return
        pair = self.pending.setdefault(stamp, {})
        pair[name] = msg
        for old in sorted(self.pending)[:-8]:
            del self.pending[old]
        if len(pair) != 2:
            return
        del self.pending[stamp]
        if self.previous and stamp <= self.previous[0]:
            return
        c = self.config['sensors']; mounts = {m['id']: (m['position'][2],m['position'][0],m['position'][1]) for m in c['rtk']}
        f, r = [enu(pair[k].latitude, pair[k].longitude, pair[k].altitude, c['gnssOrigin']) for k in ('front', 'rear')]
        expected = math.dist(mounts['rtk_front'], mounts['rtk_rear'])
        if expected < .1 or abs(math.dist(f,r)-expected) > .2:
            self.get_logger().warning('Invalid dual RTK baseline'); return
        pos, yaw = antenna_pose(f, r, mounts['rtk_front'], mounts['rtk_rear'])
        odom = Odometry(); odom.header = msg.header; odom.header.frame_id = 'map'; odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = pos
        odom.pose.pose.orientation.z = math.sin(yaw/2); odom.pose.pose.orientation.w = math.cos(yaw/2)
        for i in (0,7,14): odom.pose.covariance[i] = .0001
        odom.pose.covariance[21] = odom.pose.covariance[28] = 1.e3
        odom.pose.covariance[35] = .0002
        if self.previous:
            t, old_pos, old_yaw = self.previous; dt = (stamp-t)*1.e-9
            if 0 < dt < .5:
                vx,vy,vz = [(a-b)/dt for a,b in zip(pos,old_pos)]
                odom.twist.twist.linear.x = math.cos(yaw)*vx+math.sin(yaw)*vy
                odom.twist.twist.linear.y = -math.sin(yaw)*vx+math.cos(yaw)*vy
                odom.twist.twist.linear.z = vz
                odom.twist.twist.angular.z = math.atan2(math.sin(yaw-old_yaw),math.cos(yaw-old_yaw))/dt
        self.previous = (stamp,pos,yaw)
        for i in (0,7,14,21,28,35): odom.twist.covariance[i] = .01
        self.pub.publish(odom); self.local.publish(odom)
        tf = TransformStamped(); tf.header = odom.header; tf.child_frame_id = 'base_link'
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = pos
        tf.transform.rotation = odom.pose.pose.orientation
        self.tf.sendTransform(tf)
        p = PoseStamped(); p.header = odom.header; p.pose = odom.pose.pose
        if not self.track.poses or math.dist(pos, (self.track.poses[-1].pose.position.x,self.track.poses[-1].pose.position.y,self.track.poses[-1].pose.position.z)) > .05:
            self.track.poses.append(p); self.track.poses = self.track.poses[-5000:]
        self.track.header = odom.header; self.path_pub.publish(self.track)


def main(args=None):
    rclpy.init(args=args); node=RtkOdometry()
    try: rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException): pass
    finally:
        signal.signal(signal.SIGINT,signal.SIG_IGN)
        node.destroy_node();rclpy.try_shutdown()
