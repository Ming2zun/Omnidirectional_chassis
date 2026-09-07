import {DEFAULT_GROWTH_STAGE,LIDAR_HEIGHT,getGrowthStage,cropProfile} from './growth-stages.mjs';
import {FARM_BOUNDS,FARM_OBSTACLES,VEHICLE,WHEEL_LAYOUT,PHYSICS_RATE_HZ} from './vehicle-config.mjs';
export {VEHICLE,WHEEL_LAYOUT};
export const DT=1/PHYSICS_RATE_HZ;
export const obstacles=FARM_OBSTACLES;
export const plants=[];
for(let x=-16.8;x<=16.81;x+=2.4)for(let z=-18;z<=18;z+=1.1)plants.push({x,z,r:.26});
export const clamp=(v,a,b)=>Math.max(a,Math.min(b,v));
const approach=(a,b,d)=>a+clamp(b-a,-d,d);
const rad=d=>d*Math.PI/180;
export const rpmToMps=rpm=>rpm*Math.PI*2*VEHICLE.wheelRadiusM/60;
export const mpsToRpm=speed=>speed*60/(Math.PI*2*VEHICLE.wheelRadiusM);
const finite=v=>typeof v==='number'&&Number.isFinite(v);
export function initial(growthStage=DEFAULT_GROWTH_STAGE){
 getGrowthStage(growthStage);
 return {growthStage,x:-15.6,z:23,yaw:Math.PI,vx:0,vz:0,v:0,lateral:0,w:0,time:0,collision:false,controlMode:'coordinated',steeringReady:true,
  wheels:Object.fromEntries(WHEEL_LAYOUT.map(w=>[w.id,{steer:0,rpm:0,targetSteer:0,targetRpm:0,spin:0,slipLong:0,slipLateral:0}]))};
}
export function setWheelCommands(s,patch){
 if(!patch||typeof patch!=='object'||Array.isArray(patch)||!Object.keys(patch).length)throw new TypeError('wheels 必须是非空对象');
 const validated=[];
 for(const [id,c] of Object.entries(patch)){
  if(!s.wheels[id]||!WHEEL_LAYOUT.some(w=>w.id===id))throw new RangeError('未知车轮：'+id);
  if(!c||typeof c!=='object'||Array.isArray(c)||!Object.keys(c).length||Object.keys(c).some(k=>!['steerDeg','rpm'].includes(k)))throw new TypeError(id+' 只接受 steerDeg 和 rpm');
  if('steerDeg' in c&&(!finite(c.steerDeg)||Math.abs(c.steerDeg)>VEHICLE.maxSteerDeg))throw new RangeError('转角必须在 ±'+VEHICLE.maxSteerDeg+'° 内');
  if('rpm' in c&&(!finite(c.rpm)||Math.abs(c.rpm)>VEHICLE.maxRpm))throw new RangeError('转速必须在 ±'+VEHICLE.maxRpm+' rpm 内');
  validated.push([id,c]);
 }
 for(const [id,c] of validated){if('steerDeg' in c)s.wheels[id].targetSteer=rad(c.steerDeg);if('rpm' in c)s.wheels[id].targetRpm=c.rpm;}
 s.controlMode='independent';
}
// Wheel velocities for one rigid-body twist, respecting inner/outer wheel geometry.
export function wheelTargetsForTwist({forwardMps=0,leftMps=0,yawRate=0}){
 if(![forwardMps,leftMps,yawRate].every(finite))throw new TypeError('车体速度必须是有限数值');
 if(Math.abs(forwardMps)>5||Math.abs(leftMps)>5||Math.abs(yawRate)>2)throw new RangeError('车体指令超过原型范围');
 let peak=0;const result={};
 for(const w of WHEEL_LAYOUT){
  const left=leftMps+yawRate*w.z,forward=forwardMps-yawRate*w.x;
  let speed=Math.hypot(left,forward),angle=Math.atan2(left,forward);
  if(angle>Math.PI/2){angle-=Math.PI;speed=-speed;}else if(angle<-Math.PI/2){angle+=Math.PI;speed=-speed;}
  if(Math.abs(angle)>rad(VEHICLE.maxSteerDeg)+1e-9)throw new RangeError('当前转角限制不支持该运动');
  result[w.id]={steer:angle,rpm:mpsToRpm(speed)};peak=Math.max(peak,Math.abs(result[w.id].rpm));
 }
 if(peak>VEHICLE.maxRpm)for(const w of Object.values(result))w.rpm*=VEHICLE.maxRpm/peak;
 return result;
}
export function commandTwist(s,twist,mode='coordinated'){
 const commands=wheelTargetsForTwist(twist);
 const stopped=Object.values(commands).every(c=>Math.abs(c.rpm)<1e-10);
 for(const id of Object.keys(commands)){if(!stopped)s.wheels[id].targetSteer=commands[id].steer;s.wheels[id].targetRpm=commands[id].rpm;}
 s.controlMode=mode;
}
export function stop(s,emergency=false){
 for(const w of Object.values(s.wheels)){w.targetRpm=0;if(emergency){w.rpm=0;w.targetSteer=w.steer;}}
 if(emergency){s.vx=s.vz=s.v=s.lateral=s.w=0;}
 if(s.controlMode==='auto')s.controlMode='coordinated';
}
export function collides(x,z){
 return Math.abs(x)+VEHICLE.collisionRadiusM>FARM_BOUNDS.halfWidth||Math.abs(z)+VEHICLE.collisionRadiusM>FARM_BOUNDS.halfDepth||obstacles.some(o=>Math.hypot(x-o.x,z-o.z)<o.r+VEHICLE.collisionRadiusM);
}
// Low-speed planar force model: independent steering servos, drive servos,
// longitudinal slip, lateral tire resistance, per-contact friction circles.
// It is not a calibrated suspension/soil model.
export function tick(s,dt=DT){
 if(!finite(dt)||dt<=0||dt>1/30)throw new RangeError('积分步长须在 (0, 1/30] 秒');
 for(const w of Object.values(s.wheels))w.steer=approach(w.steer,w.targetSteer,rad(VEHICLE.steerRateDegPerSec)*dt);
 s.steeringReady=Object.values(s.wheels).every(w=>Math.abs(w.steer-w.targetSteer)<rad(3));
 const align=s.controlMode!=='independent'&&!s.steeringReady;
 const c=Math.cos(s.yaw),n=Math.sin(s.yaw),bodyLeft=c*s.vx-n*s.vz,bodyForward=n*s.vx+c*s.vz;
 let fx=0,fz=0,torque=0;
 for(const layout of WHEEL_LAYOUT){
  const w=s.wheels[layout.id];w.rpm=approach(w.rpm,align?0:w.targetRpm,VEHICLE.rpmRatePerSec*dt);
  const dx=Math.sin(w.steer),dz=Math.cos(w.steer),contactX=bodyLeft+s.w*layout.z,contactZ=bodyForward-s.w*layout.x;
  const along=contactX*dx+contactZ*dz,lateral=contactX*dz-contactZ*dx;
  w.slipLong=rpmToMps(w.rpm)-along;w.slipLateral=lateral;
  let longitudinal=clamp(w.slipLong*VEHICLE.longitudinalStiffness,-VEHICLE.motorForceN,VEHICLE.motorForceN),side=-lateral*VEHICLE.cornerStiffness;
  const maximum=VEHICLE.massKg*9.81*VEHICLE.friction/4,norm=Math.hypot(longitudinal,side);
  if(norm>maximum){longitudinal*=maximum/norm;side*=maximum/norm;}
  const wx=longitudinal*dx+side*dz,wz=longitudinal*dz-side*dx;
  fx+=wx;fz+=wz;torque+=layout.z*wx-layout.x*wz;
  w.spin=(w.spin+w.rpm*Math.PI*2/60*dt)%(Math.PI*2);
 }
 s.vx+=((c*fx+n*fz)-s.vx*35)/VEHICLE.massKg*dt;
 s.vz+=((-n*fx+c*fz)-s.vz*35)/VEHICLE.massKg*dt;
 s.w+=(torque-s.w*80)/VEHICLE.yawInertia*dt;
 if(Object.values(s.wheels).every(w=>Math.abs(w.rpm)<1e-9)&&Math.hypot(s.vx,s.vz)<.0001&&Math.abs(s.w)<.0001)s.vx=s.vz=s.w=0;
 const x=s.x+s.vx*dt,z=s.z+s.vz*dt;
 s.collision=collides(x,z);
 if(s.collision){s.vx=s.vz=s.w=0;for(const w of Object.values(s.wheels))w.rpm=0;}
 else{s.x=x;s.z=z;s.yaw+=s.w*dt;}
 const sn=Math.sin(s.yaw),cs=Math.cos(s.yaw);s.v=sn*s.vx+cs*s.vz;s.lateral=cs*s.vx-sn*s.vz;s.time+=dt;
 return s;
}
export function setGrowthStage(s,id){getGrowthStage(id);s.growthStage=id;return s;}

// Legacy ideal scan remains available for unit tests/research only.
// The interactive vehicle neither runs nor exports it; the 36-channel sensor
// data pipeline will be configured on Linux.
const cropTargetCache=new Map();
export function getCropTargets(id){getGrowthStage(id);if(!cropTargetCache.has(id))cropTargetCache.set(id,plants.map((p,i)=>{const q=cropProfile(i,id);return{x:p.x,z:p.z,r:q.radius,height:q.height};}).filter(p=>p.height>=LIDAR_HEIGHT));return cropTargetCache.get(id);}
export function scan(s){
 const targets=[...obstacles,...getCropTargets(s.growthStage)],ranges=[];
 for(let i=0;i<72;i++){
  const a=s.yaw+i*Math.PI*2/72,dx=Math.sin(a),dz=Math.cos(a);let range=20;
  for(const o of targets){const x=o.x-s.x,z=o.z-s.z,proj=x*dx+z*dz,perp=x*x+z*z-proj*proj;if(perp<=o.r*o.r){const h=Math.sqrt(o.r*o.r-perp);if(proj+h>=0)range=Math.min(range,Math.max(0,proj-h));}}
  for(const [p,d,limit] of [[s.x,dx,FARM_BOUNDS.halfWidth],[s.z,dz,FARM_BOUNDS.halfDepth]])if(Math.abs(d)>1e-6){const t=((d>0?limit:-limit)-p)/d;if(t>=0)range=Math.min(range,t);}
  ranges.push(range);
 }
 s.scan=ranges;s.nearest=Math.min(...ranges);return ranges;
}
