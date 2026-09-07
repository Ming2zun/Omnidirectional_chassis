import assert from 'node:assert/strict';
import {test} from 'node:test';
import {registerHooks} from 'node:module';
import * as T from 'three';
import {RGBELoader} from 'three/addons/loaders/RGBELoader.js';
import {WHEEL_LAYOUT,FARM_OBSTACLES,VEHICLE} from './app/vehicle-config.mjs';
import {SENSOR_CONFIG} from './app/sensor-config.mjs';

// Build the actual scene graph without a browser, image network requests or a GPU.
const hooks=registerHooks({resolve(spec,context,next){
 if(spec==='./crop-visuals')return next(spec+'.ts',context);
 return next(spec,context);
}});
const {createFarmVisuals}=await import('./app/farm-visuals.ts');
test('actual wheel hierarchy, sensor extrinsics and relocated facility collision envelopes',()=>{
 const load=T.TextureLoader.prototype.load,hdrLoad=RGBELoader.prototype.load,previousDocument=globalThis.document;
 const scene=new T.Scene();
 const radiusFrom=(root,x,z)=>{
  let radius=0;root.updateWorldMatrix(true,true);
  root.traverse(mesh=>{
   const positions=mesh.geometry?.attributes.position;if(!positions)return;
   for(let instance=0;instance<(mesh.isInstancedMesh?mesh.count:1);instance++){
    const matrix=mesh.matrixWorld.clone();if(mesh.isInstancedMesh){const local=new T.Matrix4();mesh.getMatrixAt(instance,local);matrix.multiply(local);}
    for(let i=0;i<positions.count;i++){const p=new T.Vector3().fromBufferAttribute(positions,i).applyMatrix4(matrix);radius=Math.max(radius,Math.hypot(p.x-x,p.z-z));}
   }
  });return radius;
 };
 try{
  T.TextureLoader.prototype.load=()=>new T.Texture();
  RGBELoader.prototype.load=()=>new T.Texture();
  globalThis.document={createElement:()=>({getContext:()=>({clearRect(){},fillText(){}})})};
  const visuals=createFarmVisuals(scene,{capabilities:{getMaxAnisotropy:()=>1}});
  assert.equal(visuals.wheels.length,4);
  scene.updateMatrixWorld(true);
  for(const def of WHEEL_LAYOUT){
   const wheel=visuals.wheels.find(w=>w.id===def.id);assert(wheel);assert.equal(wheel.pivot.parent,wheel.steering);
   assert.deepEqual(wheel.steering.position.toArray(),[def.x,.55,def.z]);
   wheel.steering.rotation.y=Math.PI/2;wheel.pivot.rotation.x=.8;scene.updateMatrixWorld(true);
   const center=wheel.pivot.getWorldPosition(new T.Vector3());assert(center.distanceTo(new T.Vector3(def.x,.55,def.z))<1e-10);
   // Swept wheel envelope fits the conservative vehicle collision disk.
   for(const angle of [-Math.PI/2,-Math.PI/4,0,Math.PI/4,Math.PI/2]){
    wheel.steering.rotation.y=angle;
    assert(radiusFrom(wheel.pivot,0,0)<VEHICLE.collisionRadiusM,'steered wheel must fit vehicle collider');
   }
   wheel.steering.rotation.y=0;wheel.pivot.rotation.x=0;
  }
  for(const sensor of SENSOR_CONFIG.cameras){
   const mount=visuals.cameraMounts[sensor.id];assert.deepEqual(mount.position.toArray(),sensor.position);assert.equal(mount.rotation.y,sensor.yaw);
  }
  for(const antenna of SENSOR_CONFIG.rtk)assert(visuals.rover.getObjectByName(antenna.id));
  assert(visuals.rover.getObjectByName('imu-6axis'));assert(visuals.rover.getObjectByName('lidar-36-channel'));
  for(const o of FARM_OBSTACLES.slice(0,2)){
   const group=scene.getObjectByName(o.id);assert(group);assert.equal(group.position.x,o.x);assert.equal(group.position.z,o.z);
   assert(radiusFrom(group,o.x,o.z)<=o.r,o.id+' collider must cover visual bounds');
  }
  let lines=0;scene.traverse(o=>{if(o.isLine)lines++});assert.equal(lines,0);
  visuals.dispose();
 }finally{
  scene.traverse(o=>{if(o.isInstancedMesh)o.dispose();o.geometry?.dispose();for(const m of o.material?(Array.isArray(o.material)?o.material:[o.material]):[])m.dispose()});
  T.TextureLoader.prototype.load=load;RGBELoader.prototype.load=hdrLoad;globalThis.document=previousDocument;hooks.deregister();
 }
});
