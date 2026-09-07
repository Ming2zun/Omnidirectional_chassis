import signal
from rclpy.executors import ExternalShutdownException
import json
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from four_ws_msgs.msg import FourWsCommand
from .control_math import wheel_targets, validate_wheels

IDS=('fl','fr','rl','rr')
class FourWsController(Node):
    """Reference project's interface, backed by CottonSim rather than Gazebo joints."""
    def __init__(self):
        super().__init__('cotton_four_ws_controller')
        self.declare_parameter('command_timeout',.3)
        self.declare_parameter('feedback_timeout',.3)
        self.declare_parameter('boundary_hold_deg',5.)
        self.boundary_hold=float(self.get_parameter('boundary_hold_deg').value)
        if not math.isfinite(self.boundary_hold) or not 0 <= self.boundary_hold <= 10:
            raise ValueError('boundary_hold_deg must be between 0 and 10')
        self.steering_reference=None
        self.authorized=False;self.status_at=0.;self.epoch=None
        self.timeout=float(self.get_parameter('command_timeout').value)
        self.feedback_timeout=float(self.get_parameter('feedback_timeout').value)
        self.geometry=None;self.feedback=None;self.feedback_at=0.;self.command_at=0.;self.target=None;self.was_sending=False
        self.pub=self.create_publisher(FourWsCommand,'/sim/_wheel_targets',QoSProfile(depth=1))
        self.stop_pub=self.create_publisher(String,'/sim/_control_request',QoSProfile(depth=1))
        self.create_subscription(String,'/sim/config',self.config,1)
        self.create_subscription(Twist,'/sim/cmd_vel',self.twist,1)
        self.create_subscription(FourWsCommand,'/four_ws_joint_commands',self.wheels,1)
        self.create_subscription(JointState,'/joint_states',self.joints,qos_profile_sensor_data)
        self.create_subscription(String,'/sim/status',self.status,1)
        self.create_timer(.02,self.update)
    def config(self,msg):
        self.geometry=json.loads(msg.data)['vehicle']
    def status(self,msg):
        s=json.loads(msg.data)
        epoch=(s.get('session'),s.get('resetId'))
        allowed=bool(s.get('connected') and s.get('owner')=='ros' and not s.get('estop') and not s.get('paused'))
        if not allowed or epoch!=self.epoch or not self.authorized:
            self.target=None;self.command_at=0.;self.was_sending=False;self.steering_reference=None
        self.authorized=allowed;self.status_at=time.monotonic();self.epoch=epoch
    def joints(self,msg):
        positions=dict(zip(msg.name,msg.position));names=[f'{x}_steer_joint' for x in IDS]
        if not all(n in positions and math.isfinite(positions[n]) and abs(positions[n])<=math.pi/2+1e-9 for n in names):
            self.feedback=None;return
        self.feedback=[positions[n] for n in names];self.feedback_at=time.monotonic()
    def twist(self,msg):
        if not self.authorized or time.monotonic()-self.status_at>.5 or self.geometry is None:return
        try:
            if any(not math.isfinite(v) or abs(v)>1e-9 for v in (msg.linear.z,msg.angular.x,msg.angular.y)):raise ValueError('only FLU x/y/yaw supported')
            v=self.geometry
            angles,speeds=wheel_targets(msg.linear.x,msg.linear.y,msg.angular.z,v['wheelRadiusM'],v['wheelbaseM'],v['trackM'],v['maxRpm'],
                reference_angles=self.steering_reference if self.steering_reference is not None else self.feedback,
                boundary_hold_deg=self.boundary_hold)
            if all(abs(s)<1e-10 for s in speeds) and self.feedback is not None:angles=list(self.feedback)
            self.steering_reference=list(angles)
            self.target=(angles,speeds);self.command_at=time.monotonic()
        except ValueError as e:self.get_logger().warning(str(e))
    def wheels(self,msg):
        if not self.authorized or time.monotonic()-self.status_at>.5:return
        try:
            angles=list(msg.steering_angles);speeds=list(msg.wheel_velocities);validate_wheels(angles,speeds)
            self.steering_reference=None
            self.target=(angles,speeds);self.command_at=time.monotonic()
        except ValueError as e:self.get_logger().warning(str(e))
    def update(self):
        now=time.monotonic()
        if not self.authorized or now-self.status_at>.5 or self.target is None or self.feedback is None or now-self.command_at>self.timeout or now-self.feedback_at>self.feedback_timeout:
            if self.was_sending:self.stop_pub.publish(String(data=json.dumps({'action':'stop','emergency':True})))
            self.was_sending=False;self.steering_reference=None;self.target=None;return
        angles,speeds=self.target
        # Use measured joint state for alignment. Actuator slew/inertia lives in JS once.
        if max(abs(a-b) for a,b in zip(angles,self.feedback))>math.radians(3):speeds=[0.]*4
        msg=FourWsCommand();msg.steering_angles=angles;msg.wheel_velocities=speeds;self.pub.publish(msg);self.was_sending=True

def main(args=None):
    rclpy.init(args=args);node=FourWsController()
    try:rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        signal.signal(signal.SIGINT,signal.SIG_IGN)
        node.destroy_node();rclpy.try_shutdown()
