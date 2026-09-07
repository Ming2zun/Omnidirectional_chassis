import {parentPort} from 'node:worker_threads';
import {plants,obstacles} from '../app/dynamics.mjs';
import {cropProfile} from '../app/growth-stages.mjs';
import {SENSOR_CONFIG as C} from '../app/sensor-config.mjs';
import {mountWorld} from './sensors.mjs';

export function scan36(s){
 const cfg=C.lidar,[ox,oy,oz]=mountWorld(s,cfg.position),yaw=s.yaw+cfg.yaw,c=Math.cos(yaw),n=Math.sin(yaw);
 // Explicit ideal collision geometry, not mesh-accurate LiDAR or a vendor model.
 const cylinders=[...obstacles.map(o=>({...o,height:o.id==='workshop'?7:o.id==='tank'?5:1.5})),...plants.map((p,i)=>({...p,r:cropProfile(i,s.growthStage).radius,height:cropProfile(i,s.growthStage).height}))];
 const bytes=Buffer.alloc(cfg.channels*cfg.azimuthSamples*24);let count=0;
 for(let a=0;a<cfg.azimuthSamples;a++){
  const az=a*2*Math.PI/cfg.azimuthSamples;
  for(let ring=0;ring<cfg.channels;ring++){
   const el=cfg.verticalAnglesDeg[ring]*Math.PI/180,fx=Math.cos(el)*Math.cos(az),fy=Math.cos(el)*Math.sin(az),fz=Math.sin(el);
   const dx=c*fy+n*fx,dy=fz,dz=-n*fy+c*fx;let best=cfg.rangeM+1;
   if(dy<0){const t=-oy/dy;if(t>=cfg.minRangeM)best=t}
   const aa=dx*dx+dz*dz;
   for(const o of cylinders){
    const px=ox-o.x,pz=oz-o.z,b=px*dx+pz*dz,cc=px*px+pz*pz-o.r*o.r,disc=b*b-aa*cc;
    if(disc>=0&&aa>1e-10){const root=Math.sqrt(disc);for(const t of [(-b-root)/aa,(-b+root)/aa])if(t>=cfg.minRangeM&&t<best&&oy+t*dy>=0&&oy+t*dy<=o.height)best=t}
    if(Math.abs(dy)>1e-8){const t=(o.height-oy)/dy;if(t>=cfg.minRangeM&&t<best&&(px+t*dx)**2+(pz+t*dz)**2<=o.r*o.r)best=t}
   }
   if(best>cfg.rangeM||best<cfg.minRangeM)continue;
   const off=count++*24;bytes.writeFloatLE(fx*best,off);bytes.writeFloatLE(fy*best,off+4);bytes.writeFloatLE(fz*best,off+8);bytes.writeFloatLE(1,off+12);bytes.writeUInt16LE(ring,off+16);bytes.writeFloatLE(0,off+20);
  }
 }
 return {count,data:bytes.subarray(0,count*24).toString('base64')};
}
parentPort?.on('message',({state,stampMs,session,sceneRevision,resetId})=>{const result=scan36(state);parentPort.postMessage({type:'lidar',stampMs,session,sceneRevision,resetId,...result})});
