import assert from 'node:assert/strict';
import {test} from 'node:test';
import {initial,tick,scan,DT,obstacles,commandTwist,setWheelCommands,stop,wheelTargetsForTwist,rpmToMps,VEHICLE,WHEEL_LAYOUT,collides} from './app/dynamics.mjs';
import {FARM_BOUNDS} from './app/vehicle-config.mjs';
import {SENSOR_CONFIG} from './app/sensor-config.mjs';
const near=(a,b,tol=1e-8)=>assert(Math.abs(a-b)<=tol, `${a} vs ${b} (tol ${tol})`);
const fresh=()=>Object.assign(initial(),{x:0,z:0,yaw:0});
const run=(s,seconds)=>{for(let i=0;i<Math.round(seconds/DT);i++)tick(s);return s};
const allTargets=s=>Object.fromEntries(Object.entries(s.wheels).map(([id,w])=>[id,[w.targetSteer,w.targetRpm]]));

test('200 Hz integration; symmetric forward/reverse with inertia and braking',()=>{
 for(const sign of [-1,1]){
  const s=fresh();commandTwist(s,{forwardMps:sign*1.5});tick(s);
  assert(s.v*sign>0&&s.v*sign<1.5);
  run(s,8);near(s.time,8+DT);near(s.x,0);near(s.yaw,0);assert(s.z*sign>10);near(s.v,sign*1.5,.02);
  const v=s.v;stop(s);tick(s);assert(s.v*sign>0&&Math.abs(s.v)<Math.abs(v));
  run(s,8);near(s.v,0);near(s.w,0);assert(Object.values(s.wheels).every(w=>w.rpm===0));
 }
});
test('both ±90° crab directions align then translate without unintended yaw',()=>{
 for(const sign of [-1,1]){
  const s=fresh();commandTwist(s,{leftMps:sign});
  run(s,1);near(s.x,0);assert(!s.steeringReady);assert(Object.values(s.wheels).every(w=>w.rpm===0));
  run(s,7);near(s.yaw,0);near(s.z,0,.001);assert(s.x*sign>5);near(s.lateral,sign,.015);
  for(const w of Object.values(s.wheels))near(w.steer,sign*Math.PI/2);
 }
});
test('opposite in-place turns keep the body center fixed',()=>{
 for(const sign of [-1,1]){
  const s=fresh();commandTwist(s,{yawRate:sign*.5});run(s,8);
  near(s.x,0);near(s.z,0);near(s.w,sign*.5,.01);assert(s.yaw*sign>3);
 }
});
test('turn geometry has correct inside/outside speeds and mirrored steering',()=>{
 const left=wheelTargetsForTwist({forwardMps:1.2,yawRate:.25}),right=wheelTargetsForTwist({forwardMps:1.2,yawRate:-.25});
 assert(left.fl.steer>left.fr.steer&&left.fl.steer>0);assert(left.rl.steer<0);
 assert(left.fl.rpm<left.fr.rpm);near(left.fl.rpm,left.rl.rpm);
 for(const [a,b] of [['fl','fr'],['rl','rr']]){near(left[a].steer,-right[b].steer);near(left[a].rpm,right[b].rpm)}
 const a=fresh(),b=fresh();commandTwist(a,{forwardMps:1.2,yawRate:.25});commandTwist(b,{forwardMps:1.2,yawRate:-.25});
 run(a,8);run(b,8);near(a.x,-b.x);near(a.z,b.z);near(a.yaw,-b.yaw);near(a.w,.25,.01);near(a.v,1.2,.03);
});
test('independent command changes only the selected targets and permits partial fields',()=>{
 const s=fresh();commandTwist(s,{forwardMps:1,yawRate:.2});const prior=allTargets(s);
 setWheelCommands(s,{fl:{steerDeg:90,rpm:-20}});near(s.wheels.fl.targetSteer,Math.PI/2);near(s.wheels.fl.targetRpm,-20);
 for(const id of ['fr','rl','rr'])assert.deepEqual(allTargets(s)[id],prior[id]);
 setWheelCommands(s,{fl:{rpm:13}});near(s.wheels.fl.targetSteer,Math.PI/2);assert.equal(s.controlMode,'independent');
});
test('invalid multiwheel commands are atomic, finite and range checked',()=>{
 const s=fresh();
 for(const patch of [null,[],{}, {unknown:{rpm:1}}, {fl:{}}, {fl:{speed:1}}, {fl:{rpm:NaN}}, {fl:{steerDeg:Infinity}}, {fl:{rpm:'2'}}, {fl:{steerDeg:90.01}}, {fl:{rpm:60.01}}, {fl:{rpm:20},rr:{steerDeg:-91}}]){
  const before=structuredClone(s);assert.throws(()=>setWheelCommands(s,patch));assert.deepEqual(s,before);
 }
 for(const twist of [{forwardMps:NaN},{yawRate:Infinity},{leftMps:'1'},{yawRate:2.01}])assert.throws(()=>commandTwist(s,twist));
 for(const dt of [0,-1,NaN,1/20])assert.throws(()=>tick(s,dt));
});
test('steering and RPM slew limits; wheel spin direction and RPM conversion',()=>{
 const s=fresh();setWheelCommands(s,{fl:{steerDeg:90,rpm:60},fr:{steerDeg:-90,rpm:-60}});
 tick(s);near(s.wheels.fl.steer,Math.PI/180*VEHICLE.steerRateDegPerSec*DT);near(s.wheels.fr.steer,-s.wheels.fl.steer);
 near(s.wheels.fl.rpm,VEHICLE.rpmRatePerSec*DT);near(s.wheels.fr.rpm,-s.wheels.fl.rpm);
 near(s.wheels.fl.spin,s.wheels.fl.rpm*Math.PI*2/60*DT);near(s.wheels.fr.spin,-s.wheels.fl.spin);
 near(rpmToMps(60),Math.PI*2*VEHICLE.wheelRadiusM);
});
test('common speed saturation preserves every wheel contact vector',()=>{
 const twist={forwardMps:5,leftMps:4,yawRate:2},t=wheelTargetsForTwist(twist);
 const peak=Math.max(...WHEEL_LAYOUT.map(w=>Math.hypot(twist.leftMps+twist.yawRate*w.z,twist.forwardMps-twist.yawRate*w.x)));
 const scale=rpmToMps(VEHICLE.maxRpm)/peak;
 for(const w of WHEEL_LAYOUT){
  const c=t[w.id];assert(Math.abs(c.steer)<=Math.PI/2);assert(Math.abs(c.rpm)<=VEHICLE.maxRpm);
  near(Math.sin(c.steer)*rpmToMps(c.rpm),(twist.leftMps+twist.yawRate*w.z)*scale);
  near(Math.cos(c.steer)*rpmToMps(c.rpm),(twist.forwardMps-twist.yawRate*w.x)*scale);
 }
});
test('zero twist preserves steering; emergency cancels all actuators and motion',()=>{
 const s=fresh();commandTwist(s,{leftMps:1});run(s,4);const steer=s.wheels.fl.targetSteer;
 commandTwist(s,{});near(s.wheels.fl.targetSteer,steer);assert(Object.values(s.wheels).every(w=>w.targetRpm===0));
 setWheelCommands(s,{fl:{steerDeg:0,rpm:20}});stop(s,true);
 for(const w of Object.values(s.wheels)){near(w.targetRpm,0);near(w.rpm,0);near(w.targetSteer,w.steer)}
 near(s.vx,0);near(s.vz,0);near(s.w,0);run(s,2);near(s.vx,0);near(s.vz,0);near(s.w,0);
});
test('conflicting four-wheel commands stay finite and bounded',()=>{
 const s=fresh();
 for(let k=0;k<30;k++){
  setWheelCommands(s,Object.fromEntries(WHEEL_LAYOUT.map((w,i)=>[w.id,{steerDeg:90*Math.sin(k*2.1+i*1.7),rpm:60*Math.cos(k*1.3+i*2.2)}])));
  run(s,.5);
  for(const v of [s.x,s.z,s.yaw,s.vx,s.vz,s.w])assert(Number.isFinite(v));
  assert(Math.hypot(s.vx,s.vz)<8);assert(Math.abs(s.w)<8);
  for(const w of Object.values(s.wheels)){assert(Math.abs(w.steer)<=Math.PI/2);assert(Math.abs(w.rpm)<=60)}
 }
});
test('relocated obstacles block entry and allow reversing away; farm bounds block',()=>{
 for(const o of obstacles){
  const s=fresh();s.x=o.x;s.z=o.z+o.r+VEHICLE.collisionRadiusM+2;s.yaw=Math.PI;commandTwist(s,{forwardMps:2});
  let hit=false;for(let i=0;i<5/DT;i++){tick(s);hit ||=s.collision}assert(hit,o.id);assert(!collides(s.x,s.z));
  const contactZ=s.z;commandTwist(s,{forwardMps:-1});run(s,2);assert(s.z>contactZ+1);assert(!s.collision);
 }
 const s=fresh();s.z=FARM_BOUNDS.halfDepth-VEHICLE.collisionRadiusM-.2;commandTwist(s,{forwardMps:2});run(s,3);assert(s.collision);assert(s.z<=FARM_BOUNDS.halfDepth-VEHICLE.collisionRadiusM);
 assert(!collides(-23,13));assert(!collides(23,13));
});
test('sensor mounts, rates and core-enabled streams agree with requested equipment',()=>{
 const c=SENSOR_CONFIG;assert.equal(c.streamingEnabled,true);assert.deepEqual(c.gnssOrigin,{latitudeDeg:31.241423,longitudeDeg:119.23123,altitudeM:2,anchor:'initial_vehicle_origin',initialHeadingDeg:0});
 assert.equal(c.clock.source,'system');assert.equal(c.clock.useSimTime,false);
 near(DT,1/200);for(const hz of [c.imu.rateHz,...c.rtk.map(r=>r.rateHz)])assert.equal((1/DT)%hz,0);
 assert.equal(c.rtk.length,2);c.rtk.forEach(r=>{assert.equal(r.rateHz,10);assert.equal(r.enabled,true);assert(r.outputFields.includes('latitude_deg'))});
 near(Math.hypot(...c.rtk[0].position.map((v,i)=>v-c.rtk[1].position[i])),1.6);
 assert.equal(c.imu.rateHz,100);assert.equal(c.imu.outputFields.length,6);assert.equal(c.imu.enabled,true);
 assert.deepEqual(c.cameras.map(x=>x.id),['front','rear','left','right']);
 for(const camera of c.cameras){const [x,,z]=camera.position;assert(x*Math.sin(camera.yaw)+z*Math.cos(camera.yaw)>1.3)}
 assert.equal(c.lidar.channels,36);assert.equal(c.lidar.renderRays,false);assert.equal(c.lidar.enabled,true);assert(c.lidar.position[2]>0);
 const s=fresh();run(s,1);assert(!('scan' in s));assert(!('nearest' in s));assert(!('latitude' in s));
});
test('legacy research scan remains opt-in and is not a 36-channel sensor',()=>{
 const s=fresh();const ranges=scan(s);assert.equal(ranges.length,72);assert(ranges.every(v=>Number.isFinite(v)&&v>=0&&v<=20));
 const o=obstacles[2];s.x=o.x;s.z=o.z+o.r+4;s.yaw=Math.PI;near(scan(s)[0],4);
});
