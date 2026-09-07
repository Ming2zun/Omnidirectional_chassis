import {randomUUID} from 'node:crypto';
import {Worker} from 'node:worker_threads';
import {initial,tick,DT,stop,setWheelCommands,commandTwist,setGrowthStage} from '../app/dynamics.mjs';
import {SENSOR_CONFIG} from '../app/sensor-config.mjs';
import {VEHICLE,WHEEL_LAYOUT,PHYSICS_RATE_HZ} from '../app/vehicle-config.mjs';
import {sample,rtkSamples} from './sensors.mjs';

export class Simulation {
 constructor(){this.state=initial();this.paused=false;this.owner='manual';this.estop=false;this.lastCommand=-Infinity;this.seq=new Map();this.session=randomUUID();this.lastImu=structuredClone(this.state);this.lastImuTime=0;this.ticks=0;this.resetId=0;this.sceneRevision=0;this.sceneChangedAtMs=0;this.reason='';this.auto=false;this.waypoint=1;this.path=[];for(let i=0;i<5;i++){const x=-15.6+i*2.4;if(i===0)this.path.push({x,z:23});this.path.push({x,z:i%2===0?-23:23});if(i<4)this.path.push({x:x+2.4,z:i%2===0?-23:23})}}
 snapshot(){return {...structuredClone(this.state),paused:this.paused,resetId:this.resetId,sceneRevision:this.sceneRevision,sceneChangedAtMs:this.sceneChangedAtMs,owner:this.owner,estop:this.estop,auto:this.auto,sensorsStreaming:!this.paused,reason:this.reason}}
 disconnect(){stop(this.state,true);this.auto=false;this.owner='manual';this.lastCommand=-Infinity;this.seq.clear();this.reason='bridge disconnected'}
 command(m,now=performance.now(),wall=Date.now()){
  if(!m||m.session!==this.session||!['manual','ros'].includes(m.source)||!Number.isSafeInteger(m.seq)||m.seq<0||!Number.isFinite(m.sentMs)||Math.abs(wall-m.sentMs)>500)throw Error('stale or invalid command');
  if(m.seq<=(this.seq.get(m.source)??-1))throw Error('out of order command');
  this.seq.set(m.source,m.seq);
  const a=m.action;
  if(a==='emergencyStop'){this.estop=true;this.auto=false;stop(this.state,true);this.reason='emergency stop';return}
  if(a==='clearEmergency'){this.estop=false;stop(this.state,true);this.lastCommand=-Infinity;this.reason='';return}
  if(a==='owner'){
   if(!['manual','ros'].includes(m.value))throw Error('invalid owner');
   stop(this.state,true);this.auto=false;this.owner=m.value;this.lastCommand=-Infinity;this.reason='';return;
  }
  if(a==='stage'){const old=this.state.growthStage;setGrowthStage(this.state,m.value);if(old!==m.value){this.sceneRevision++;this.sceneChangedAtMs=wall}return}
  if(m.source!==this.owner)throw Error('control belongs to '+this.owner);
  if(a==='stop'){this.auto=false;stop(this.state,Boolean(m.emergency));this.lastCommand=-Infinity;return}
  if(a==='pause'){this.paused=Boolean(m.value);this.auto=false;stop(this.state,true);this.lastCommand=-Infinity;return}
  if(a==='reset'){this.resetId++;this.sceneChangedAtMs=wall;const time=this.state.time;this.state=initial(this.state.growthStage);this.state.time=time;this.lastImu=structuredClone(this.state);this.lastImuTime=time;this.auto=false;this.lastCommand=-Infinity;return}
  if(this.estop)throw Error('emergency stop is latched');
  if(a==='step'){if(!this.paused)throw Error('pause before stepping');tick(this.state);return}
  if(a==='autopilot'){this.auto=Boolean(m.value);this.waypoint=1;stop(this.state);return}
  if(a==='mode'){if(!['coordinated','independent'].includes(m.value))throw Error('invalid mode');this.auto=false;stop(this.state);this.state.controlMode=m.value;return}
  if(this.paused)throw Error('resume before driving');
  if(a==='drive')commandTwist(this.state,m.twist);
  else if(a==='wheels')setWheelCommands(this.state,m.wheels);
  else throw Error('unknown action');
  this.lastCommand=now;this.auto=false;this.reason='';
 }
 advance(now){
  if(this.paused)return;
  if(!this.auto && now-this.lastCommand>500){stop(this.state,true);if(this.lastCommand!==-Infinity)this.reason='command timeout';this.lastCommand=-Infinity}
  if(this.auto && !this.estop){const p=this.path[this.waypoint];if(!p){this.auto=false;stop(this.state)}else{const dx=p.x-this.state.x,dz=p.z-this.state.z,d=Math.hypot(dx,dz),a=Math.atan2(Math.sin(Math.atan2(dx,dz)-this.state.yaw),Math.cos(Math.atan2(dx,dz)-this.state.yaw));if(d<.5)this.waypoint++;commandTwist(this.state,{forwardMps:Math.abs(a)>.4?0:Math.min(1.5,d),yawRate:Math.max(-.6,Math.min(.6,a*.5))},'auto')}}
  tick(this.state);if(this.state.collision&&this.auto){this.auto=false;stop(this.state,true)}this.ticks++;
 }
}

export function isCurrentScan(sim,m){return m.session===sim.session&&m.sceneRevision===sim.sceneRevision&&m.resetId===sim.resetId}

export function reschedule(sim,next,now){
 const lag=now-next;
 if(lag<=50)return {next,droppedSteps:0};
 // Drop the backlog, but only a suspension as long as the command watchdog
 // invalidates ownership. Ordinary OS scheduling jitter is not a disconnect.
 if(lag>=500){sim.disconnect();sim.reason='simulation overrun; commands cleared'}
 return {next:now,droppedSteps:Math.floor(lag/(DT*1000))};
}

export function startCore(){
 const sim=new Simulation();let socket,closing=false,timer,next=performance.now(),busy=false,droppedSteps=0;
 const worker=new Worker(new URL('./lidar-worker.mjs',import.meta.url));
 const send=o=>{if(socket?.readyState===1 && socket.bufferedAmount<1024*1024)socket.send(JSON.stringify(o))};
 worker.on('message',m=>{busy=false;if(isCurrentScan(sim,m))send(m)});worker.on('error',e=>{busy=false;console.error('LiDAR worker:',e.message)});
 function connect(){
  socket=new WebSocket(process.env.COTTON_BRIDGE_URL??'ws://127.0.0.1:8765/core');
  socket.addEventListener('open',()=>{sim.session=randomUUID();sim.seq.clear();send({type:'hello',version:1,session:sim.session,sensors:SENSOR_CONFIG,vehicle:VEHICLE,wheels:WHEEL_LAYOUT,physicsRateHz:PHYSICS_RATE_HZ});console.log('[仿真核心] 已连接 ROS 桥接，200 Hz，系统时间')});
  socket.addEventListener('message',e=>{let m;try{m=JSON.parse(e.data);sim.command(m);if(['stage','reset'].includes(m.action))send({type:'state',session:sim.session,stampMs:Date.now(),state:sim.snapshot()});send({type:'ack',source:m.source,seq:m.seq,ok:true})}catch(error){send({type:'ack',source:m?.source,seq:m?.seq,ok:false,error:error.message})}});
  socket.addEventListener('error',()=>{});
  socket.addEventListener('close',()=>{sim.disconnect();if(!closing)setTimeout(connect,1000)});
 }
 connect();
 timer=setInterval(()=>{
  const now=performance.now();let count=0;
  // Never integrate an unbounded catch-up burst after CPU suspension.
  const schedule=reschedule(sim,next,now);next=schedule.next;droppedSteps+=schedule.droppedSteps;
  while(next<=now && count++<10){
   sim.advance(now);next+=5;
   if(sim.paused)continue;
   if(sim.ticks%2===0){
    const stampMs=Date.now()-(now-(next-5));
    const data=sample(sim.state,sim.lastImu,Math.max(DT,sim.state.time-sim.lastImuTime),stampMs);
    sim.lastImu=structuredClone(sim.state);sim.lastImuTime=sim.state.time;
    send({type:'sample',session:sim.session,...data,state:sim.snapshot(),rtk:sim.ticks%20===0?rtkSamples(sim.state):undefined,droppedSteps});
    if(sim.ticks%20===0&&!busy&&SENSOR_CONFIG.lidar.enabled){busy=true;worker.postMessage({state:sim.state,stampMs,session:sim.session,sceneRevision:sim.sceneRevision,resetId:sim.resetId})}
   }
  }
  // Paused state still reports connection/control changes, never old sensor samples.
  if(sim.paused && count>0)send({type:'state',session:sim.session,stampMs:Date.now(),state:sim.snapshot()});
 },2);
 function close(){if(closing)return;closing=true;clearInterval(timer);sim.disconnect();socket?.close();worker.terminate().finally(()=>process.exit(0))}
 process.on('SIGINT',close);process.on('SIGTERM',close);
 return sim;
}
if(process.argv[1]===new URL(import.meta.url).pathname)startCore();
