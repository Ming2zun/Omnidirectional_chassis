import assert from 'node:assert/strict';
import {test,after} from 'node:test';
import {registerHooks} from 'node:module';
import {DT} from './app/dynamics.mjs';
const data=source=>'data:text/javascript,'+encodeURIComponent(source);
const threeUrl=import.meta.resolve('three');
const threeMock=data(`export * from '${threeUrl}';
export class WebGLRenderer {
 constructor(){this.domElement=Object.assign(new EventTarget(),{tagName:'CANVAS',closest(){return null},focus(){},remove(){}});this.shadowMap={};}
 setPixelRatio(){} setSize(){} render(scene,camera){globalThis.__worldTestCamera=camera.clone()} dispose(){}
}`);
const controlMock=data(`import {Vector3} from '${threeUrl}';export class OrbitControls{constructor(){this.target=new Vector3()}update(){}dispose(){}}`);
const composerMock=data('export class EffectComposer{constructor(){this.passes=[]}addPass(p){this.passes.push(p)}setPixelRatio(){}setSize(){}render(){globalThis.__worldTestCamera=this.passes[0].camera.clone()}dispose(){}}');
const renderMock=data('export class RenderPass{constructor(scene,camera){this.camera=camera}}');
const aoMock=data('export class GTAOPass{dispose(){}}');
const outputMock=data('export class OutputPass{dispose(){}}');
const farmMock=data(`import {Group} from '${threeUrl}';export function createFarmVisuals(scene){const rover=new Group();scene.add(rover);return {rover,wheels:['fl','fr','rl','rr'].map(id=>({id,steering:new Group(),pivot:new Group()})),setGrowthStage(){},dispose(){}}}`);
const replacements=new Map([
 ['three',threeMock],['three/addons/controls/OrbitControls.js',controlMock],
 ['three/addons/postprocessing/EffectComposer.js',composerMock],['three/addons/postprocessing/RenderPass.js',renderMock],
 ['three/addons/postprocessing/GTAOPass.js',aoMock],['three/addons/postprocessing/OutputPass.js',outputMock],['./farm-visuals',farmMock]
]);
const hooks=registerHooks({resolve(spec,context,next){
 if(context.parentURL?.endsWith('/app/world.ts')&&replacements.has(spec))return {url:replacements.get(spec),shortCircuit:true};
 return next(spec,context);
}});
const {createWorld}=await import('./app/world.ts');
after(()=>hooks.deregister());
function setup(){
 const previous=Object.fromEntries(['window','ResizeObserver','requestAnimationFrame','cancelAnimationFrame','devicePixelRatio'].map(k=>[k,globalThis[k]]));
 let callback,now=performance.now(),canvas;
 globalThis.window=new EventTarget();globalThis.devicePixelRatio=1;
 globalThis.ResizeObserver=class {observe(){}disconnect(){}};
 globalThis.requestAnimationFrame=fn=>{callback=fn;return 1};
 globalThis.cancelAnimationFrame=()=>{callback=undefined};
 const api=createWorld({clientWidth:1024,clientHeight:768,appendChild(c){canvas=c}},()=>{});
 const key=(type,key,repeat=false)=>{const e=new Event(type,{cancelable:true});Object.defineProperties(e,{key:{value:key},repeat:{value:repeat},target:{value:canvas}});window.dispatchEvent(e)};
 const frames=count=>{for(let i=0;i<count;i++){now+=1000/120;callback(now)}};
 return {api,key,frames,close(){api.dispose();assert.equal(window.cottonSim,undefined);assert.equal(callback,undefined);for(const [k,v] of Object.entries(previous))globalThis[k]=v;delete globalThis.__worldTestCamera}};
}
const moving=s=>Object.values(s.wheels).some(w=>w.targetRpm!==0);
test('world API pause, single-step, growth switching, snapshot isolation and reset',()=>{
 const h=setup();try{
  const a=h.api;assert.throws(()=>a.step());a.drive({forwardMps:1});h.frames(120);assert(a.state().time>.9);
  a.pause(true);const before=a.state();h.frames(120);assert.deepEqual(a.state(),before);
  a.step();assert(Math.abs(a.state().time-before.time-DT)<1e-8);
  const movingState=a.state();a.growthStage('opening');const stage=a.state();assert.equal(stage.growthStage,'opening');assert.equal(stage.time,movingState.time);assert.deepEqual(stage.wheels,movingState.wheels);
  const snapshot=a.state();snapshot.wheels.fl.targetRpm=999;assert.notEqual(a.state().wheels.fl.targetRpm,999);
  a.reset();assert.equal(a.state().growthStage,'opening');assert.equal(a.state().time,0);assert(!moving(a.state()));
 }finally{h.close()}
});
test('all six views select correct camera pose/FOV; invalid views are atomic',()=>{
 const h=setup();try{
  for(const id of ['orbit','follow','front','rear','left','right']){
   h.api.view(id);assert.equal(h.api.state().cameraView,id);assert.equal(globalThis.__worldTestCamera.fov,['orbit','follow'].includes(id)?48:90);
  }
  const before=h.api.state();assert.throws(()=>h.api.view('missing'));assert.deepEqual(h.api.state(),before);
  h.api.view('driver');assert.equal(h.api.state().cameraView,'front');
 }finally{h.close()}
});
test('emergency stop ignores held-key autorepeat until a fresh key press',()=>{
 const h=setup();try{
  h.key('keydown','w');assert(moving(h.api.state()));h.frames(20);
  h.key('keydown',' ');assert(!moving(h.api.state()));
  h.key('keydown','w',true);assert(!moving(h.api.state()),'held W must not undo emergency stop');
  h.key('keyup','w');h.key('keydown','w');assert(moving(h.api.state()));
  h.api.emergencyStop();h.key('keydown','w',true);assert(!moving(h.api.state()));
 }finally{h.close()}
});
test('manual/API mode changes discard stale keyboard releases',()=>{
 const h=setup();try{
  h.key('keydown','w');h.api.command({fl:{rpm:12,steerDeg:20}});
  const command=h.api.state();h.key('keyup','w');assert.deepEqual(h.api.state(),command,'stale key release must not overwrite single-wheel command');
  h.key('keydown','w');h.api.mode('independent');h.key('keyup','w');assert.equal(h.api.state().controlMode,'independent');
  h.key('keydown','w');h.api.drive({leftMps:1});const drive=h.api.state();h.key('keyup','w');assert.deepEqual(h.api.state(),drive);
 }finally{h.close()}
});
test('blur stops the vehicle, discards stale keyboard state and preserves pause',()=>{
 const h=setup();try{
  h.key('keydown','w');h.api.pause(true);window.dispatchEvent(new Event('blur'));
  assert(h.api.state().paused);assert(!moving(h.api.state()));h.key('keyup','w');assert(!moving(h.api.state()));
 }finally{h.close()}
});



test('quality switching keeps vehicle, motion and camera state intact',()=>{
 const h=setup();try{
  h.api.drive({forwardMps:1});h.frames(120);h.api.view('left');h.api.pause(true);
  const before=h.api.state();
  h.api.quality('low');assert.deepEqual(h.api.state(),{...before,graphicsQuality:'low'});
  assert.equal(globalThis.__worldTestCamera.fov,90);
  h.api.quality('high');assert.deepEqual(h.api.state(),before);
  assert.throws(()=>h.api.quality('invalid'));assert.deepEqual(h.api.state(),before);
  h.api.quality('low');h.api.pause(false);h.frames(120);assert(h.api.state().time>before.time+.9);
 }finally{h.close()}
});
