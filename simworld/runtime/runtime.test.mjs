import {test} from 'node:test';
import assert from 'node:assert/strict';
import {Simulation,reschedule} from './core.mjs';
import {initial,DT} from '../app/dynamics.mjs';
import {poseENU,rtkSamples,imuSample,enuToGeodetic,mountWorld,sceneToENU} from './sensors.mjs';
import {scan36} from './lidar-worker.mjs';
const near=(a,b,tol=1e-8)=>assert(Math.abs(a-b)<tol,`${a} != ${b}`);
const command=(s,action,extra={},source='manual',seq=1)=>s.command({session:s.session,source,seq,sentMs:1000,action,...extra},100,1000);
test('WGS84 origin, heading, RTK baseline and antenna height',()=>{
 const s=initial();assert.deepEqual(poseENU(s).position,[0,0,0]);near(poseENU(s).yaw,Math.PI/2);
 const center=enuToGeodetic([0,0,0]);near(center.latitude,31.241423);near(center.longitude,119.23123);near(center.altitude,2,1e-6);
 const [f,r]=rtkSamples(s);assert(f.latitude>r.latitude);near(f.altitude,5.03,1e-5);near(r.altitude,5.03,1e-5);
 const a=sceneToENU(...mountWorld(s,[0,3.03,.8])),b=sceneToENU(...mountWorld(s,[0,3.03,-.8]));near(Math.hypot(...a.map((v,i)=>v-b[i])),1.6);
 s.x+=1;near(poseENU(s).position[0],1);s.z-=1;near(poseENU(s).position[1],1);
});
test('stationary six-axis IMU measures +g; acceleration rotates into FLU',()=>{
 const s=initial(),prev=structuredClone(s);assert.deepEqual(imuSample(s,prev,DT),{linearAcceleration:[0,0,9.80665],angularVelocity:[0,0,0]});
 s.vz=-DT;near(imuSample(s,prev,DT).linearAcceleration[0],1);
});
test('owner, stale/session rejection, latched emergency, atomic invalid wheels',()=>{
 const s=new Simulation();command(s,'owner',{value:'ros'});assert.throws(()=>command(s,'drive',{twist:{forwardMps:1}},'manual',2));
 command(s,'drive',{twist:{forwardMps:1}},'ros');assert(s.state.wheels.fl.targetRpm>0);
 command(s,'emergencyStop',{},'manual',3);assert.throws(()=>command(s,'drive',{twist:{forwardMps:1}},'ros',2));assert(s.estop);near(s.state.wheels.fl.targetRpm,0);
 command(s,'clearEmergency',{},'manual',4);command(s,'drive',{twist:{forwardMps:1}},'ros',3);
 const before=structuredClone(s.state);assert.throws(()=>command(s,'wheels',{wheels:{fl:{rpm:9},fr:{rpm:61}}},'ros',4));assert.deepEqual(s.state,before);
 assert.throws(()=>s.command({session:'old',source:'ros',seq:8,sentMs:1000,action:'stop'},100,1000));
 assert.throws(()=>s.command({session:s.session,source:'ros',seq:8,sentMs:0,action:'stop'},100,1000));
});
test('monotonic watchdog, paused/reset time behavior, disconnect clears commands',()=>{
 const s=new Simulation();command(s,'drive',{twist:{forwardMps:1}});s.advance(110);assert(s.state.wheels.fl.rpm>0);s.advance(601);near(s.state.wheels.fl.rpm,0);near(s.state.v,0);
 command(s,'pause',{value:true},'manual',2);const t=s.state.time;s.advance(1000);near(s.state.time,t);command(s,'step',{},'manual',3);near(s.state.time,t+DT);command(s,'reset',{},'manual',4);near(s.state.time,t+DT);s.disconnect();assert.equal(s.owner,'manual');
});
test('36-ring binary cloud has finite FLU points and hits ground at sensor height',()=>{
 const cloud=scan36(initial()),bytes=Buffer.from(cloud.data,'base64');assert.equal(bytes.length,cloud.count*24);assert(cloud.count>100);
 const rings=new Set();let ground=false;
 for(let i=0;i<cloud.count;i++){const o=i*24,x=bytes.readFloatLE(o),y=bytes.readFloatLE(o+4),z=bytes.readFloatLE(o+8);assert([x,y,z].every(Number.isFinite));assert(Math.hypot(x,y,z)<=30.001);const ring=bytes.readUInt16LE(o+16);assert(ring<36);rings.add(ring);ground ||=Math.abs(z+2.6)<1e-4;}
 assert(ground);assert(rings.size>10);
});

test('opening default; stage switch invalidates old scans without resetting vehicle',async()=>{
 const {isCurrentScan}=await import('./core.mjs');const s=new Simulation();
 assert.equal(s.state.growthStage,'opening');
 const tag={session:s.session,sceneRevision:s.sceneRevision,resetId:s.resetId};
 assert(isCurrentScan(s,tag));const before=structuredClone(s.state);
 command(s,'stage',{value:'seedling'});
 assert.equal(s.sceneRevision,1);assert.equal(s.sceneChangedAtMs,1000);assert(!isCurrentScan(s,tag));
 assert.deepEqual({...s.state,growthStage:before.growthStage},before);
 command(s,'stage',{value:'opening'},'manual',2);assert.equal(s.sceneRevision,2);assert(!isCurrentScan(s,tag));
 assert.throws(()=>command(s,'stage',{value:'invalid'},'manual',3));assert.equal(s.sceneRevision,2);
 const current={...tag,sceneRevision:2};assert(isCurrentScan(s,current));
 command(s,'reset',{},'manual',4);assert(!isCurrentScan(s,current));
});
test('36-line scans reflect seedling/opening geometry immediately',()=>{
 const low=scan36(initial('seedling')),high=scan36(initial('opening'));
 assert.notEqual(low.data,high.data);
 const cropHits=cloud=>{const bytes=Buffer.from(cloud.data,'base64');let count=0;for(let i=0;i<cloud.count;i++){const h=bytes.readFloatLE(i*24+8)+2.6;if(h>.4&&h<1.6)count++}return count};
 assert(cropHits(high)>cropHits(low));
});

test('browser can change the environment while ROS owns vehicle control',()=>{
 const s=new Simulation();command(s,'owner',{value:'ros'});
 command(s,'drive',{twist:{forwardMps:1}},'ros');
 const wheels=structuredClone(s.state.wheels);
 command(s,'stage',{value:'seedling'},'manual',2);
 assert.equal(s.state.growthStage,'seedling');assert.equal(s.owner,'ros');assert.deepEqual(s.state.wheels,wheels);
});

test('short scheduling stalls drop backlog without revoking ROS ownership',()=>{
 const s=new Simulation();command(s,'owner',{value:'ros'});
 command(s,'drive',{twist:{forwardMps:1}},'ros');
 assert.deepEqual(reschedule(s,100,140),{next:100,droppedSteps:0});
 assert.deepEqual(reschedule(s,100,180),{next:180,droppedSteps:16});
 assert.equal(s.owner,'ros');assert.equal(s.seq.get('ros'),1);
 s.advance(180);assert(s.state.wheels.fl.rpm>0);
 // Catch-up limits do not extend the independent command watchdog.
 s.advance(601);assert.equal(s.state.wheels.fl.rpm,0);assert.equal(s.reason,'command timeout');
});

test('long suspension still clears motion and requires control reacquisition',()=>{
 const s=new Simulation();command(s,'owner',{value:'ros'});
 command(s,'drive',{twist:{forwardMps:1}},'ros');s.advance(110);
 assert.equal(reschedule(s,100,600).droppedSteps,100);
 assert.equal(s.owner,'manual');assert.equal(s.state.wheels.fl.rpm,0);
 assert.match(s.reason,/overrun/);
 assert.throws(()=>command(s,'drive',{twist:{forwardMps:1}},'ros',2),/control belongs/);
});
