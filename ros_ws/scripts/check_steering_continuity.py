"""Replay ROS controller outputs through the actual JS vehicle dynamics, without a live service."""
import json,math,subprocess,time,shutil
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
from geometry_msgs.msg import Twist
from cotton_sim_bridge.controller import FourWsController
root=Path(__file__).resolve().parents[2]
program='''
import readline from 'node:readline';
import {initial,tick,setWheelCommands} from './app/dynamics.mjs';
let state=initial();
for await(const line of readline.createInterface({input:process.stdin})){
 const {angles,speeds}=JSON.parse(line),ids=['fl','fr','rl','rr'];
 setWheelCommands(state,Object.fromEntries(ids.map((id,i)=>[id,{steerDeg:angles[i]*180/Math.PI,rpm:speeds[i]*30/Math.PI}])));
 for(let j=0;j<4;j++)tick(state);
 console.log(JSON.stringify({angles:ids.map(id=>state.wheels[id].steer),speed:Math.hypot(state.v,state.lateral),collision:state.collision}));
}
'''
def replay(hold):
 proc=subprocess.Popen([shutil.which('node'),'--input-type=module','-e',program],cwd=root/'simworld',stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True)
 node=SimpleNamespace(geometry={'wheelRadiusM':.55,'wheelbaseM':2.,'trackM':2.4,'maxRpm':60.},
    feedback=[0.]*4,steering_reference=None,boundary_hold=hold,pub=Mock(),stop_pub=Mock(),target=None,
    feedback_at=0.,command_at=0.,timeout=.3,feedback_timeout=.3,authorized=True,status_at=time.monotonic(),epoch=("test",0),was_sending=False,get_logger=lambda:Mock())
 blocked=0;speeds=[];max_jump=0;previous=None;turn_stops=0
 try:
  for step in range(650):
   t=step*.02;cmd=Twist()
   if t<11:
    cmd.linear.y=1.;cmd.angular.z=.02*math.cos(t*2*math.pi)
   else:cmd.linear.x=1.
   node.status_at=time.monotonic();FourWsController.twist(node,cmd);node.feedback_at=time.monotonic();FourWsController.update(node)
   msg=node.pub.publish.call_args.args[0]
   proc.stdin.write(json.dumps({'angles':list(msg.steering_angles),'speeds':list(msg.wheel_velocities)})+'\n');proc.stdin.flush()
   sample=json.loads(proc.stdout.readline());node.feedback=sample['angles'];assert not sample['collision']
   if 3<t<11:
    blocked+=all(abs(v)<1e-9 for v in msg.wheel_velocities);speeds.append(sample['speed'])
    if previous is not None:max_jump=max(max_jump,max(abs(a-b) for a,b in zip(msg.steering_angles,previous)))
    previous=list(msg.steering_angles)
   if 11<=t<12:turn_stops+=all(abs(v)<1e-9 for v in msg.wheel_velocities)
  return {'blocked_frames':blocked,'minimum_speed':min(speeds),'maximum_target_jump_deg':math.degrees(max_jump),'large_turn_stop_frames':turn_stops}
 finally:
  proc.stdin.close();proc.wait(timeout=5)
old=replay(0);new=replay(5)
assert old['blocked_frames']>100,old
assert new['blocked_frames']==0,new
assert new['minimum_speed']>.7,new
assert new['maximum_target_jump_deg']<3,new
assert new['large_turn_stop_frames']>20,new
out={'before':old,'after':new}
(root/'simworld/outputs/linux').mkdir(parents=True,exist_ok=True)
(root/'simworld/outputs/linux/steering-continuity.json').write_text(json.dumps(out,indent=2))
print(json.dumps(out,indent=2))
