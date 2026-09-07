// @ts-nocheck
import * as T from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {EffectComposer} from 'three/addons/postprocessing/EffectComposer.js';
import {RenderPass} from 'three/addons/postprocessing/RenderPass.js';
import {GTAOPass} from 'three/addons/postprocessing/GTAOPass.js';
import {OutputPass} from 'three/addons/postprocessing/OutputPass.js';
import {createFarmVisuals} from './farm-visuals';
import {initial,tick,setGrowthStage,setWheelCommands,commandTwist,stop,DT} from './dynamics.mjs';
import {getGrowthStage} from './growth-stages.mjs';
import {SENSOR_CONFIG} from './sensor-config.mjs';
import {createRemoteClient} from './remote-client.mjs';
import {createCameraStream} from './camera-stream.mjs';

export function createWorld(host,update,options={}){
 let graphicsQuality=options.quality==='low'?'low':'high',lastDraw=-Infinity;
 const pixelRatio=()=>graphicsQuality==='low'?Math.min(devicePixelRatio,1)*.65:Math.min(devicePixelRatio,1.5);
 const scene=new T.Scene(),renderer=new T.WebGLRenderer({antialias:false});
 renderer.setPixelRatio(pixelRatio());renderer.shadowMap.enabled=graphicsQuality==='high';renderer.shadowMap.type=T.PCFSoftShadowMap;
 renderer.toneMapping=T.ACESFilmicToneMapping;renderer.toneMappingExposure=1.05;renderer.outputColorSpace=T.SRGBColorSpace;
 renderer.domElement.tabIndex=0;host.appendChild(renderer.domElement);
 const camera=new T.PerspectiveCamera(48,1,.08,480);camera.position.set(-10,5.1,31.5);
 const controls=new OrbitControls(camera,renderer.domElement);controls.target.set(-8,1,2);controls.maxPolarAngle=Math.PI*.485;controls.minDistance=3;controls.maxDistance=130;controls.enableDamping=true;controls.enabled=false;
 const visuals=createFarmVisuals(scene,renderer),{rover,wheels}=visuals;
 const target=new T.WebGLRenderTarget(1,1,{type:T.HalfFloatType});target.samples=2;
 const composer=new EffectComposer(renderer,target),renderPass=new RenderPass(scene,camera);composer.addPass(renderPass);
 const ao=new GTAOPass(scene,camera,1,1,undefined,{radius:.35,thickness:.4,distanceExponent:1,samples:8});ao.blendIntensity=.55;composer.addPass(ao);
 const output=new OutputPass();composer.addPass(output);
 const path=[];
 for(let i=0;i<5;i++){const x=-15.6+i*2.4;if(i===0)path.push({x,z:23});path.push({x,z:i%2===0?-23:23});if(i<4)path.push({x:x+2.4,z:i%2===0?-23:23});}
 let state=initial(),paused=false,view='follow',waypoint=1,targetSpeed=1.5,accum=0,last=performance.now(),frameId=0,steps=0;
 let remote,remoteState={},remoteStatus={connected:false,error:''},cameraStream,lastStamp=0;
 const snapshot=()=>({...structuredClone(state),graphicsQuality,paused,auto:options.remote?Boolean(remoteState.auto):state.controlMode==='auto',cameraView:view,sensorsStreaming:Boolean(options.remote&&remoteStatus.connected&&!paused),remote: Boolean(options.remote),bridgeConnected:remoteStatus.connected,bridgeError:remoteStatus.error});
 const emit=()=>update(snapshot());
 const wrap=a=>Math.atan2(Math.sin(a),Math.cos(a)),clamp=(v,a,b)=>Math.min(b,Math.max(a,v));
 const advance=()=>{
  if(state.controlMode==='auto'){
   const p=path[waypoint];
   if(!p)stop(state);
   else{
    const dx=p.x-state.x,dz=p.z-state.z,dist=Math.hypot(dx,dz),angle=wrap(Math.atan2(dx,dz)-state.yaw);
    if(dist<.5)waypoint++;
    commandTwist(state,{forwardMps:Math.abs(angle)>.4?0:Math.min(targetSpeed,dist),yawRate:clamp(angle*1.5,-.6,.6)},'auto');
   }
  }
  tick(state);
  if(state.collision&&state.controlMode==='auto')stop(state);
  if(++steps%Math.round(1/(DT*10))===0)emit();
 };
 const updateVehicle=()=>{
  rover.position.set(state.x,0,state.z);rover.rotation.y=state.yaw;
  for(const wheel of wheels){const s=state.wheels[wheel.id];wheel.steering.rotation.y=s.steer;wheel.pivot.rotation.x=s.spin;}
 };
 const draw=()=>{
  updateVehicle();
  if(view==='orbit')controls.update();
  else if(view==='follow'){
   const p=new T.Vector3(state.x,0,state.z),dir=new T.Vector3(Math.sin(state.yaw),0,Math.cos(state.yaw));
   camera.position.lerp(p.clone().addScaledVector(dir,-9).add(new T.Vector3(4,4.7,0)),.12);camera.lookAt(p.clone().add(new T.Vector3(0,1.4,0)));
  }else{
   const sensor=SENSOR_CONFIG.cameras.find(c=>c.id===view);
   const origin=rover.localToWorld(new T.Vector3(...sensor.position));
   const direction=new T.Vector3(Math.sin(sensor.yaw+state.yaw),0,Math.cos(sensor.yaw+state.yaw));
   camera.position.copy(origin);camera.lookAt(origin.clone().addScaledVector(direction,20));
  }
  if(graphicsQuality==='low')renderer.render(scene,camera);else composer.render();
 };
 const animate=now=>{const elapsed=Math.min((now-last)/1000,.15);last=now;if(!options.remote&&!paused){accum+=elapsed;while(accum>=DT){advance();accum-=DT;}}if(graphicsQuality==='high'||now-lastDraw>=1000/30){draw();lastDraw=now;}else updateVehicle();if(cameraStream&&remoteStatus.connected)cameraStream.capture(state,lastStamp,remote?.session);frameId=requestAnimationFrame(animate)};
 const resize=()=>{const w=Math.max(1,host.clientWidth),h=Math.max(1,host.clientHeight);renderer.setSize(w,h);composer.setPixelRatio(graphicsQuality==='high'?pixelRatio():1);composer.setSize(graphicsQuality==='high'?w:1,graphicsQuality==='high'?h:1);camera.aspect=w/h;camera.updateProjectionMatrix()};
 const observer=new ResizeObserver(resize);observer.observe(host);resize();
 const keys=new Set();
 const key=e=>{
  const k=e.key.toLowerCase();if(!['w','a','s','d','q','e',' '].includes(k))return;
  if(e.type==='keydown'&&(['INPUT','TEXTAREA','SELECT','BUTTON','SUMMARY','A'].includes(e.target.tagName)||e.target.isContentEditable||e.target.closest('[role="radiogroup"],[role="combobox"]')))return;
  if(e.type==='keyup'&&!keys.has(k))return;
  if(e.type==='keydown'&&e.repeat&&!keys.has(k))return;
  e.preventDefault();if(e.type==='keydown')keys.add(k);else keys.delete(k);
  if(keys.has(' ')){keys.clear();if(remote){try{remote.command({action:'emergencyStop'})}catch{}return}stop(state,true);emit();return;}
  const twist={forwardMps:((keys.has('w')?1:0)-(keys.has('s')?1:0))*targetSpeed,leftMps:((keys.has('q')?1:0)-(keys.has('e')?1:0))*targetSpeed,yawRate:((keys.has('a')?1:0)-(keys.has('d')?1:0))*.5};
  if(remote){try{remote.command({action:'drive',twist},keys.size>0)}catch{}return}
  commandTwist(state,twist);emit();
 };
 const blur=()=>{keys.clear();if(remote){try{remote.command({action:'stop'})}catch{}return}stop(state);emit()},focus=()=>renderer.domElement.focus();
 window.addEventListener('keydown',key);window.addEventListener('keyup',key);window.addEventListener('blur',blur);renderer.domElement.addEventListener('pointerdown',focus);
 const api={
  quality:value=>{
   if(!['high','low'].includes(value))throw Error('画质可用 high、low');
   if(value===graphicsQuality)return snapshot();
   graphicsQuality=value;renderer.setPixelRatio(pixelRatio());renderer.shadowMap.enabled=value==='high';renderer.shadowMap.needsUpdate=true;
   scene.traverse(o=>{if(o.material)for(const m of Array.isArray(o.material)?o.material:[o.material])m.needsUpdate=true});
   resize();lastDraw=-Infinity;emit();draw();return snapshot();
  },
  growthStage:id=>{getGrowthStage(id);visuals.setGrowthStage(id);setGrowthStage(state,id);emit();draw();return snapshot()},
  command:patch=>{setWheelCommands(state,patch);keys.clear();emit();return snapshot()},
  drive:twist=>{commandTwist(state,twist);keys.clear();emit();return snapshot()},
  mode:value=>{if(!['coordinated','independent'].includes(value))throw Error('未知控制模式');keys.clear();stop(state);state.controlMode=value;emit()},
  stop:()=>{keys.clear();stop(state);emit()},
  emergencyStop:()=>{keys.clear();stop(state,true);emit();draw()},
  state:snapshot,
  sensors:()=>structuredClone(SENSOR_CONFIG),
  reset:()=>{keys.clear();state=initial(state.growthStage);paused=false;waypoint=1;accum=0;steps=0;emit();draw()},
  pause:v=>{paused=Boolean(v);accum=0;emit()},
  step:()=>{if(!paused)throw Error('请先暂停');advance();emit();draw()},
  speed:v=>{if(!Number.isFinite(v)||v<.3||v>3)throw Error('目标车速范围为 0.3–3 m/s');targetSpeed=v},
  autopilot:v=>{keys.clear();stop(state);if(v){state.controlMode='auto';let best=Infinity;path.forEach((p,i)=>{const d=Math.hypot(p.x-state.x,p.z-state.z);if(d<best){best=d;waypoint=Math.min(i+1,path.length-1)}})}emit()},
  view:value=>{if(value==='driver')value='front';const sensor=SENSOR_CONFIG.cameras.find(c=>c.id===value);if(!['orbit','follow'].includes(value)&&!sensor)throw Error('未知视角');view=value;controls.enabled=view==='orbit';camera.fov=sensor?.fovDeg??48;camera.updateProjectionMatrix();if(view==='orbit'){camera.position.set(30,20,38);controls.target.set(-3,0,0)}emit();draw()},
  dispose:()=>{remote?.dispose();cameraStream?.dispose();cancelAnimationFrame(frameId);observer.disconnect();controls.dispose();window.removeEventListener('keydown',key);window.removeEventListener('keyup',key);window.removeEventListener('blur',blur);renderer.domElement.removeEventListener('pointerdown',focus);scene.traverse(o=>{if(o.isInstancedMesh)o.dispose();o.geometry?.dispose();if(o.material)for(const m of Array.isArray(o.material)?o.material:[o.material])m.dispose()});visuals.dispose();ao.dispose();output.dispose();composer.dispose();renderer.dispose();renderer.domElement.remove();if(window.cottonSim===api)delete window.cottonSim;},
 };
 if(options.remote){
  cameraStream=createCameraStream(renderer,scene);
  remote=createRemoteClient(m=>{
   if(state.growthStage!==m.state.growthStage)visuals.setGrowthStage(m.state.growthStage);
   state=m.state;remoteState=m.state;if(!remoteStatus.connected)remoteStatus={connected:true,error:''};paused=m.state.paused;lastStamp=m.stampMs;emit();
  },()=>{},status=>{remoteStatus=status;emit()});
  const transmit=(action,value,persistent=false)=>{keys.clear();remote.command({action,...value},persistent)};
  Object.assign(api,{
   growthStage:value=>transmit('stage',{value}),command:wheels=>transmit('wheels',{wheels},true),drive:twist=>transmit('drive',{twist},true),
   mode:value=>transmit('mode',{value}),stop:()=>transmit('stop',{}),emergencyStop:()=>transmit('emergencyStop',{}),clearEmergency:()=>transmit('clearEmergency',{}),
   owner:value=>transmit('owner',{value}),reset:()=>transmit('reset',{}),pause:value=>transmit('pause',{value}),step:()=>transmit('step',{}),autopilot:value=>transmit('autopilot',{value})
  });
 }
 window.cottonSim=api;emit();frameId=requestAnimationFrame(animate);return api;
}
