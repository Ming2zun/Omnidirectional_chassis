"""Fixed-front follower + ROS wheel controller replay through the real JS dynamics."""
import json,math,subprocess,time,shutil
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
from geometry_msgs.msg import Pose,PoseStamped,Twist
from cotton_sim_bridge.controller import FourWsController
from cotton_sim_bridge.path_follower import PathFollower
root=Path(__file__).resolve().parents[2]
program='''
import readline from 'node:readline';
import {initial,tick,setWheelCommands} from './app/dynamics.mjs';
import {poseENU} from './runtime/sensors.mjs';
const state=initial(),ids=['fl','fr','rl','rr'];
for await(const line of readline.createInterface({input:process.stdin})){
 const {angles,speeds}=JSON.parse(line);
 setWheelCommands(state,Object.fromEntries(ids.map((id,i)=>[id,{steerDeg:angles[i]*180/Math.PI,rpm:speeds[i]*30/Math.PI}])));
 tick(state);tick(state);
 console.log(JSON.stringify({...poseENU(state),angles:ids.map(id=>state.wheels[id].steer),speed:Math.hypot(state.v,state.lateral),collision:state.collision}));
}
'''
def replay(points):
 proc=subprocess.Popen([shutil.which('node'),'--input-type=module','-e',program],cwd=root/'simworld',stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True)
 controller=SimpleNamespace(geometry={'wheelRadiusM':.55,'wheelbaseM':2.,'trackM':2.4,'maxRpm':60.},
  feedback=[0.]*4,steering_reference=None,boundary_hold=5.,pub=Mock(),stop_pub=Mock(),target=None,
  feedback_at=0.,command_at=0.,timeout=.3,feedback_timeout=.3,authorized=True,status_at=time.monotonic(),was_sending=False,get_logger=lambda:Mock())
 pose=Pose();pose.orientation.z=math.sin(math.pi/4);pose.orientation.w=math.cos(math.pi/4)
 path=[]
 for x,y in points:
  p=PoseStamped();p.pose.position.x=float(x);p.pose.position.y=float(y);path.append(p)
 follower=SimpleNamespace(path=path,pose=pose,index=0,pub=Mock(),status={'owner':'ros'},started=True,
  status_at=0.,updated=0.,get_parameter=lambda name:SimpleNamespace(value={'lookahead':1.5,'speed':1.}[name]))
 max_lateral=0.;minimum_forward=1.;sample=None;finished_at=None
 try:
  for step in range(9000):
   now=time.monotonic();controller.status_at=now;controller.feedback_at=now
   if step%5==0:
    follower.status_at=now;follower.updated=now
    if follower.path:
     PathFollower.update(follower);cmd=follower.pub.publish.call_args.args[0]
    else:
     cmd=Twist()
     if finished_at is None:finished_at=step
    max_lateral=max(max_lateral,abs(cmd.linear.y));minimum_forward=min(minimum_forward,cmd.linear.x)
    FourWsController.twist(controller,cmd)
   if step%2==0:FourWsController.update(controller)
   msg=controller.pub.publish.call_args.args[0]
   proc.stdin.write(json.dumps({'angles':list(msg.steering_angles),'speeds':list(msg.wheel_velocities)})+'\n');proc.stdin.flush()
   sample=json.loads(proc.stdout.readline());controller.feedback=sample['angles'];assert not sample['collision']
   pose.position.x,pose.position.y=map(float,sample['position'][:2])
   pose.orientation.z=math.sin(sample['yaw']/2);pose.orientation.w=math.cos(sample['yaw']/2)
   if finished_at is not None and step-finished_at>100:break
  error=math.hypot(pose.position.x-points[-1][0],pose.position.y-points[-1][1])
  result={'goal':points[-1],'position':sample['position'],'goal_error_m':error,'seconds':step*.01,'maximum_lateral_command':max_lateral,'minimum_forward_command':minimum_forward,'final_speed':sample['speed']}
  assert finished_at is not None and error<.25,result
  assert max_lateral==0 and minimum_forward>=0 and sample['speed']<.02,result
  return result
 finally:proc.stdin.close();proc.wait(timeout=5)
results=[replay([(0,0),(0,3),(3,3)]),replay([(0,-3)])]
(root/'simworld/outputs/linux').mkdir(parents=True,exist_ok=True)
(root/'simworld/outputs/linux/fixed-front.json').write_text(json.dumps(results,indent=2))
print(json.dumps(results,indent=2))
