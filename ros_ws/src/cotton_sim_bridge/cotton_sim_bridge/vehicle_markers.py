"""High-clearance chassis and measured wheel transforms, in ROS FLU."""
import json
import math
import signal
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


class VehicleMarkers(Node):
    def __init__(self):
        super().__init__('cotton_vehicle_markers')
        self.config = None
        self.pub = self.create_publisher(MarkerArray, '/sim/vehicle_markers', 1)
        self.create_subscription(String, '/sim/config', self.configure,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(.1, self.publish)

    def configure(self, msg):
        self.config = json.loads(msg.data)

    def publish(self):
        if not self.config:
            return
        result = MarkerArray()
        # Remove the old ground cube from already-open RViz displays. Keep the
        # vehicle IDs (1..15) stable so an update cannot leave stale parts.
        removed = Marker()
        removed.header.frame_id = 'map'
        removed.ns = 'cotton_vehicle'
        removed.id = 0
        removed.action = Marker.DELETE
        result.markers.append(removed)
        def add(frame, kind, pos, size, color, rotation=None):
            m = Marker()
            m.header.frame_id = frame
            m.ns = 'cotton_vehicle'
            m.id = len(result.markers)
            m.type = kind
            m.action = Marker.ADD
            m.frame_locked = True
            m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, pos)
            m.pose.orientation.w = 1.
            if rotation:
                m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = rotation
            m.scale.x, m.scale.y, m.scale.z = map(float, size)
            m.color.r, m.color.g, m.color.b, m.color.a = color
            result.markers.append(m)
        green = (.08, .48, .2, 1.)
        add('base_link', Marker.CUBE, (0, 0, 1.9), (2.5, 2., .3), green)
        add('base_link', Marker.CUBE, (.2, 0, 2.35), (1.2, 1.2, .65), (.2, .5, .7, .7))
        add('base_link', Marker.ARROW, (1.2, 0, 2.05), (.9, .12, .12), (1., .65, .05, 1.))
        radius = self.config['vehicle']['wheelRadiusM']
        for wheel in self.config['wheels']:
            add('base_link', Marker.CUBE, (wheel['z'], wheel['x'], 1.25), (.16, .16, 1.4), green)
            frame = wheel['id'] + '_wheel'
            add(frame, Marker.CYLINDER, (0, 0, 0), (radius*2, radius*2, .32),
                (.09, .09, .09, 1.), (math.sqrt(.5), 0., 0., math.sqrt(.5)))
            add(frame, Marker.CUBE, (0, 0, radius*.8), (.12, .36, .12), (.95, .95, .9, 1.))
        self.pub.publish(result)


def main(args=None):
    rclpy.init(args=args)
    node = VehicleMarkers()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()
