// @ts-nocheck
import * as T from 'three';
import {SENSOR_CONFIG} from './sensor-config.mjs';
export function createCameraStream(renderer,scene){
 let ws,closed=false,retry,last=0,index=0,busy=false;
 const cameras=SENSOR_CONFIG.cameras.map(c=>({config:c,camera:new T.PerspectiveCamera(c.fovDeg,c.width/c.height,.08,100),target:new T.WebGLRenderTarget(c.width,c.height),pixels:new Uint8Array(c.width*c.height*4)}));
 function connect(){ws=new WebSocket(`ws://${location.hostname||'127.0.0.1'}:8765/camera`);ws.onclose=()=>{if(!closed)retry=setTimeout(connect,1000)}}connect();
 return {
  capture(state,stampMs,session){
   if(busy||ws.readyState!==1||state.paused||!session||performance.now()-last<50||Date.now()-stampMs>1000||ws.bufferedAmount>256*1024)return;
   last=performance.now();busy=true;
   const previous=renderer.getRenderTarget(),shadowAuto=renderer.shadowMap.autoUpdate;renderer.shadowMap.autoUpdate=false;
   try{for(const entry of [cameras[index++%cameras.length]]){
    const {config:c,camera,target,pixels}=entry,[x,y,z]=c.position,n=Math.sin(state.yaw),cs=Math.cos(state.yaw);
    camera.position.set(state.x+x*cs+z*n,y,state.z-x*n+z*cs);
    camera.lookAt(camera.position.clone().add(new T.Vector3(Math.sin(state.yaw+c.yaw),0,Math.cos(state.yaw+c.yaw))));
    renderer.setRenderTarget(target);renderer.render(scene,camera);renderer.readRenderTargetPixelsAsync(target,0,0,c.width,c.height,pixels).then(()=>{
    if(closed||ws.readyState!==1||Date.now()-stampMs>c.maxLatencyMs)return;
    const header=new TextEncoder().encode(JSON.stringify({id:c.id,width:c.width,height:c.height,stampMs,session}));
    const data=new Uint8Array(4+header.length+pixels.length);new DataView(data.buffer).setUint32(0,header.length,true);data.set(header,4);data.set(pixels,4+header.length);ws.send(data);
    }).catch(()=>{}).finally(()=>{busy=false});
   }}finally{renderer.setRenderTarget(previous);renderer.shadowMap.autoUpdate=shadowAuto}
  },
  dispose(){closed=true;clearTimeout(retry);ws.close();for(const c of cameras)c.target.dispose()}
 };
}
