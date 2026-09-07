import signal
from rclpy.executors import ExternalShutdownException
import asyncio
import base64
import json
import math
import os
import struct
import time
import numpy as np
import websockets
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus, JointState, PointCloud2, PointField, Image, CameraInfo
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from four_ws_msgs.msg import FourWsCommand

IDS=('fl','fr','rl','rr')
def stamp(ms):
    ns=round(ms*1_000_000);return Time(sec=ns//1_000_000_000,nanosec=ns%1_000_000_000)
def quat(yaw):return (0.,0.,math.sin(yaw/2),math.cos(yaw/2))
def setq(q,values):q.x,q.y,q.z,q.w=map(float,values)
def setv(v,values):v.x,v.y,v.z=map(float,values)
def tf(parent,child,xyz,q,t):
    m=TransformStamped();m.header.frame_id=parent;m.child_frame_id=child;m.header.stamp=t;setv(m.transform.translation,xyz);setq(m.transform.rotation,q);return m

class Bridge(Node):
    def __init__(self):
        super().__init__('cotton_sim_bridge')
        self.declare_parameter('publish_truth_tf', True)
        self.core=None;self.session=None;self.config=None;self.state={};self.browsers=set();self.camera_clients=set();self.seq={'manual':0,'ros':0};self.tick=0;self.last_core_at=0.;self.camera_at={};self.last_stamp=0.;self.last_browser=0.;self.last_static=0.;self.loop=None;self.tasks=set();self.last_joints=None
        self.pub_imu=self.create_publisher(Imu,'/sim/imu/data_raw',qos_profile_sensor_data)
        self.pub_rtk={i:self.create_publisher(NavSatFix,f'/sim/rtk/{i}/fix',qos_profile_sensor_data) for i in ['front','rear']}
        self.pub_odom=self.create_publisher(Odometry,'/sim/ground_truth/odom',qos_profile_sensor_data)
        self.pub_joint=self.create_publisher(JointState,'/joint_states',qos_profile_sensor_data)
        self.pub_lidar=self.create_publisher(PointCloud2,'/sim/lidar/points',qos_profile_sensor_data)
        self.pub_images={i:self.create_publisher(Image,f'/sim/camera/{i}/image_raw',qos_profile_sensor_data) for i in ['front','rear','left','right']}
        self.pub_info={i:self.create_publisher(CameraInfo,f'/sim/camera/{i}/camera_info',qos_profile_sensor_data) for i in self.pub_images}
        self.pub_config=self.create_publisher(String,'/sim/config',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.pub_status=self.create_publisher(String,'/sim/status',1);self.pub_ack=self.create_publisher(String,'/sim/command_status',1)
        self.tf=TransformBroadcaster(self);self.static_tf=StaticTransformBroadcaster(self)
        self.create_subscription(FourWsCommand,'/sim/_wheel_targets',self.wheels,1)
        self.create_subscription(String,'/sim/_control_request',self.control,1)
        self.create_service(SetBool,'/sim/ros_control',self.ros_control)
        self.create_service(SetBool,'/sim/pause',self.pause)
        self.create_service(Trigger,'/sim/emergency_stop',lambda q,r:self.trigger(r,'emergencyStop'))
        self.create_service(Trigger,'/sim/clear_emergency',lambda q,r:self.trigger(r,'clearEmergency'))
        self.create_service(Trigger,'/sim/reset',lambda q,r:self.trigger(r,'reset'))
        self.create_timer(.1,self.status)
    def schedule(self,coro):
        task=self.loop.create_task(coro);self.tasks.add(task);task.add_done_callback(self.tasks.discard)
    def connected(self):return self.core is not None and self.session is not None and time.monotonic()-self.last_core_at<.5
    async def send_core(self,source,command):
        if not self.connected():return
        self.seq[source]+=1
        m={**command,'source':source,'seq':self.seq[source],'session':self.session,'sentMs':time.time_ns()/1e6}
        try:await asyncio.wait_for(self.core.send(json.dumps(m,allow_nan=False)),.2)
        except (Exception,asyncio.TimeoutError):pass
    def wheels(self,msg):
        wheels={i:{'steerDeg':a*180/math.pi,'rpm':v*30/math.pi} for i,a,v in zip(IDS,msg.steering_angles,msg.wheel_velocities)}
        self.schedule(self.send_core('ros',{'action':'wheels','wheels':wheels}))
    def control(self,msg):
        try:
            m=json.loads(msg.data)
            if m.get('action')=='stop':self.schedule(self.send_core('ros',m))
        except ValueError:pass
    def trigger(self,response,action,value=None):
        response.success=self.connected();response.message='Request queued; confirmation on /sim/command_status' if response.success else 'Simulation core offline'
        if response.success:self.schedule(self.send_core('ros',{'action':action,'value':value}))
        return response
    def ros_control(self,request,response):return self.trigger(response,'owner','ros' if request.data else 'manual')
    def pause(self,request,response):return self.trigger(response,'pause',request.data)
    def status(self):
        if self.config:self.pub_config.publish(String(data=json.dumps(self.config)))
        status={'session':self.session,'growthStage':self.state.get('growthStage'),'sceneRevision':self.state.get('sceneRevision',0),'sceneChangedAtMs':self.state.get('sceneChangedAtMs',0),'resetId':self.state.get('resetId'),'connected':self.connected(),'owner':self.state.get('owner','manual'),'estop':self.state.get('estop',False),'paused':self.state.get('paused',False),'reason':self.state.get('reason',''),'cameras':{i:time.monotonic()-self.camera_at.get(i,0)<2 for i in self.pub_images},'droppedSteps':getattr(self,'dropped_steps',0)}
        self.pub_status.publish(String(data=json.dumps(status)))
    def publish_sample(self,m):
        t=stamp(m['stampMs']);s=m['state'];self.state=s;self.last_stamp=m['stampMs'];self.dropped_steps=m.get('droppedSteps',0)
        imu=Imu();imu.header.stamp=t;imu.header.frame_id='imu_link';imu.orientation_covariance[0]=-1.;setv(imu.linear_acceleration,m['imu']['linearAcceleration']);setv(imu.angular_velocity,m['imu']['angularVelocity']);self.pub_imu.publish(imu)
        for fix in m.get('rtk') or []:
            r=NavSatFix();r.header.stamp=t;r.header.frame_id=fix['id'];r.status.status=NavSatStatus.STATUS_FIX;r.status.service=NavSatStatus.SERVICE_GPS
            r.latitude=float(fix['latitude']);r.longitude=float(fix['longitude']);r.altitude=float(fix['altitude']);r.position_covariance_type=NavSatFix.COVARIANCE_TYPE_UNKNOWN;self.pub_rtk[fix['id'].removeprefix('rtk_')].publish(r)
        self.tick+=1
        if self.tick%2:return
        odom=Odometry();odom.header.stamp=t;odom.header.frame_id='sim_world';odom.child_frame_id='base_link';setv(odom.pose.pose.position,m['pose']['position']);setq(odom.pose.pose.orientation,quat(m['pose']['yaw']));setv(odom.twist.twist.linear,[s['v'],s['lateral'],0]);setv(odom.twist.twist.angular,[0,0,s['w']]);self.pub_odom.publish(odom)
        joints=JointState();joints.header.stamp=t
        joints.name=[f'{i}_steer_joint' for i in IDS]+[f'{i}_wheel_joint' for i in IDS]
        joints.position=[float(s['wheels'][i]['steer']) for i in IDS]+[float(s['wheels'][i]['spin']) for i in IDS]
        steering_velocity=[0.]*4
        if self.last_joints:
            old_reset,old_stamp,angles=self.last_joints;dt=(m['stampMs']-old_stamp)/1000
            if old_reset==s.get('resetId') and 0<dt<.2:steering_velocity=[(joints.position[i]-angles[i])/dt for i in range(4)]
        self.last_joints=(s.get('resetId'),m['stampMs'],joints.position[:4])
        joints.velocity=steering_velocity+[s['wheels'][i]['rpm']*math.pi/30 for i in IDS];self.pub_joint.publish(joints)
        transforms=[tf('sim_world','base_link',m['pose']['position'],quat(m['pose']['yaw']),t)] if self.get_parameter('publish_truth_tf').value else []
        if self.config:
            for wheel in self.config['wheels']:
                i=wheel['id'];transforms.append(tf('base_link',f'{i}_steer',[wheel['z'],wheel['x'],.55],quat(s['wheels'][i]['steer']),t))
                spin=s['wheels'][i]['spin'];transforms.append(tf(f'{i}_steer',f'{i}_wheel',[0,0,0],[0,math.sin(spin/2),0,math.cos(spin/2)],t))
        self.tf.sendTransform(transforms)
    def publish_static(self):
        c=self.config['sensors'];t=stamp(time.time_ns()/1e6);frames=[]
        for s in [*c['rtk'],c['imu'],c['lidar']]:
            x,y,z=s['position'];name='imu_link' if s['id']=='imu' else s['id'];frames.append(tf('base_link',name,[z,x,y],quat(s.get('yaw',0)),t))
        for cam in c['cameras']:
            x,y,z=cam['position'];name=f"camera_{cam['id']}";frames.append(tf('base_link',name,[z,x,y],quat(cam['yaw']),t));frames.append(tf(name,name+'_optical',[0,0,0],[-.5,.5,-.5,.5],t))
        self.static_tf.sendTransform(frames)
    def publish_lidar(self,m):
        if m.get('session')!=self.session or m.get('sceneRevision')!=self.state.get('sceneRevision') or m.get('resetId')!=self.state.get('resetId'):return
        cloud=PointCloud2();cloud.header.stamp=stamp(m['stampMs']);cloud.header.frame_id='lidar_front';cloud.height=1;cloud.width=m['count'];cloud.is_bigendian=False;cloud.point_step=24;cloud.row_step=cloud.width*24;cloud.is_dense=True
        cloud.fields=[PointField(name=n,offset=o,datatype=d,count=1) for n,o,d in [('x',0,7),('y',4,7),('z',8,7),('intensity',12,7),('ring',16,4),('time',20,7)]]
        cloud.data=base64.b64decode(m['data']);
        if len(cloud.data)==cloud.row_step:self.pub_lidar.publish(cloud)
    def publish_camera(self,data):
        if len(data)<4 or not self.config or not self.connected():return
        size=struct.unpack_from('<I',data)[0]
        if size>2048 or len(data)<4+size:return
        m=json.loads(data[4:4+size]);i=m['id'];configs={c['id']:c for c in self.config['sensors']['cameras']};c=configs[i]
        if m.get('session')!=self.session or m.get('width')!=c['width'] or m.get('height')!=c['height'] or abs(time.time()*1000-m['stampMs'])>c.get('maxLatencyMs',5000):return
        w,h=c['width'],c['height'];raw=data[4+size:]
        if len(raw)!=w*h*4:return
        pixels=np.frombuffer(raw,dtype=np.uint8).reshape(h,w,4)[::-1,:,:3].copy()
        img=Image();img.header.stamp=stamp(m['stampMs']);img.header.frame_id=f'camera_{i}_optical';img.width=w;img.height=h;img.encoding='rgb8';img.is_bigendian=0;img.step=w*3;img.data=pixels.tobytes();self.pub_images[i].publish(img)
        info=CameraInfo();info.header=img.header;info.width=w;info.height=h;info.distortion_model='plumb_bob';info.d=[0.]*5;f=h/(2*math.tan(math.radians(c['fovDeg'])/2));info.k=[f,0.,w/2,0.,f,h/2,0.,0.,1.];info.r=[1.,0.,0.,0.,1.,0.,0.,0.,1.];info.p=[f,0.,w/2,0.,0.,f,h/2,0.,0.,0.,1.,0.];self.pub_info[i].publish(info);self.camera_at[i]=time.monotonic()
    async def broadcast(self,m):
        text=json.dumps(m)
        for ws in list(self.browsers):
            # A blocked renderer must never back-pressure control or ROS publication.
            if ws.transport.get_write_buffer_size()>256*1024:continue
            try:await asyncio.wait_for(ws.send(text),.02)
            except Exception:pass
    async def handler(self,ws,path):
        if path=='/core':
            if self.core is not None:await ws.close(1008,'core already connected');return
            self.core=ws;self.last_core_at=time.monotonic()
            try:
                async for raw in ws:
                    m=json.loads(raw);self.last_core_at=time.monotonic()
                    if m['type']=='hello':
                        self.config=m;self.session=m['session'];self.seq={'manual':0,'ros':0};self.publish_static();await self.broadcast(m)
                    elif m['type']=='sample':
                        self.publish_sample(m)
                        if time.monotonic()-self.last_browser>.05:self.last_browser=time.monotonic();await self.broadcast({'type':'state','session':self.session,'stampMs':m['stampMs'],'state':m['state']})
                    elif m['type']=='state':
                        self.state=m['state'];self.status()
                        if time.monotonic()-self.last_browser>.05:self.last_browser=time.monotonic();await self.broadcast(m)
                    elif m['type']=='ack':self.pub_ack.publish(String(data=json.dumps(m)));await self.broadcast(m)
                    elif m['type']=='lidar':self.publish_lidar(m)
            except (ValueError,KeyError,websockets.ConnectionClosed) as e:
                if rclpy.ok():self.get_logger().warning(str(e))
            finally:self.core=None;self.session=None;await self.broadcast({'type':'offline'})
        elif path=='/browser':
            self.browsers.add(ws)
            client_seq=-1
            if self.config and self.connected():await ws.send(json.dumps(self.config))
            try:
                async for raw in ws:
                    m=json.loads(raw)
                    if not isinstance(m,dict):continue
                    # The bridge supplies the authoritative source/session/sequence envelope.
                    if m.get('session')!=self.session or not isinstance(m.get('seq'),int) or m['seq']<=client_seq or not isinstance(m.get('sentMs'),(int,float)) or abs(time.time()*1000-m['sentMs'])>500:continue
                    client_seq=m['seq']
                    if m.get('action') in ['drive','wheels','stop','pause','stage','reset','step','mode','autopilot','owner','emergencyStop','clearEmergency']:await self.send_core('manual',m)
            except (ValueError,websockets.ConnectionClosed):pass
            finally:
                self.browsers.discard(ws)
                if not self.browsers:await self.send_core('manual',{'action':'stop','emergency':True})
        elif path=='/camera':
            if self.camera_clients:await ws.close(1008,'camera renderer already connected');return
            self.camera_clients.add(ws)
            try:
                async for data in ws:
                    if isinstance(data,bytes):
                        try:self.publish_camera(data)
                        except (ValueError,KeyError,TypeError):pass
            except websockets.ConnectionClosed:pass
            finally:self.camera_clients.discard(ws)
        else:await ws.close(1008,'unknown endpoint')

async def run(node):
    node.loop=asyncio.get_running_loop()
    async with websockets.serve(node.handler,'127.0.0.1',8765,max_size=2**20,ping_interval=2,ping_timeout=5,origins=[None,'http://127.0.0.1:3000','http://localhost:3000']):
        node.get_logger().info('WebSocket bridge listening on 127.0.0.1:8765; system time, no /clock')
        while rclpy.ok() and not node.stopping:rclpy.spin_once(node,timeout_sec=0);await asyncio.sleep(.001)

def main(args=None):
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node=Bridge();node.stopping=False
    # Let the WebSocket context close while ROS publishers are still alive.
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: setattr(node, 'stopping', True))
    try:asyncio.run(run(node))
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        signal.signal(signal.SIGINT,signal.SIG_IGN)
        node.destroy_node();rclpy.try_shutdown()
