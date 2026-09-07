import assert from 'node:assert/strict';
import * as T from 'three';
import {GROWTH_STAGES,buildCropRecords} from './app/growth-stages.mjs';
import {initial,tick,scan,commandTwist,setGrowthStage,plants,getCropTargets} from './app/dynamics.mjs';
import {createCropVisuals} from './app/crop-visuals.ts';

assert.equal(GROWTH_STAGES.length,5);assert.equal(initial().growthStage,'opening');
const variants=Object.fromEntries(GROWTH_STAGES.map(s=>[s.id,buildCropRecords(plants,s.id)]));
assert(variants.seedling.cotyledons.length>0);assert.equal(variants.seedling.cotton.length,0);assert.equal(variants.seedling.buds.length,0);
assert(variants.squaring.buds.length>0);assert.equal(variants.squaring.petals.length,0);assert.equal(variants.squaring.bolls.length,0);
assert(variants.flowering.petals.length>0);assert(new Set(variants.flowering.petals.map(r=>r.c)).size>1);assert.equal(variants.flowering.cotton.length,0);
assert(variants.boll.bolls.length>0);assert.equal(variants.boll.petals.length,0);assert.equal(variants.boll.cotton.length,0);
assert(variants.opening.cotton.length>0);assert(variants.opening.husks.length>0);assert(variants.opening.leaves.length<variants.boll.leaves.length);
assert.deepEqual(buildCropRecords(plants,'seedling'),variants.seedling);

// Switching must not move the car, advance time, or erase velocity.
const state=initial();commandTwist(state,{forwardMps:1.2,yawRate:.2});for(let i=0;i<90;i++)tick(state);
const frozen=Object.fromEntries(['x','z','yaw','vx','vz','v','lateral','w','time','collision','wheels','controlMode'].map(k=>[k,structuredClone(state[k])]));
for(const s of GROWTH_STAGES){setGrowthStage(state,s.id);for(const [k,v] of Object.entries(frozen))assert.deepEqual(state[k],v);assert(!('scan' in state));}
const before=structuredClone(state);assert.throws(()=>setGrowthStage(state,'unknown'));assert.deepEqual(state,before);
assert.equal(getCropTargets('seedling').length,0);assert.equal(getCropTargets('squaring').length,0);assert(getCropTargets('flowering').length>0);assert(getCropTargets('boll').length>0);
const probe=initial('seedling');probe.x=-15.6;probe.z=plants[10].z;probe.yaw=-Math.PI/2;scan(probe);const aboveSeedlings=probe.scan[0];setGrowthStage(probe,'boll');scan(probe);assert(probe.scan[0]<aboveSeedlings);assert(probe.scan[0]<1.2);
assert.equal(initial('boll').growthStage,'boll');

// Repeated switching reuses all GPU instance buffers and the same scene objects.
const scene=new T.Scene(),fiber=new T.DataTexture(new Uint8Array([255,255,255,255]),1,1);
const crop=createCropVisuals(scene,plants,fiber),root=scene.children[0],meshes=[...root.children],buffers=meshes.map(m=>m.instanceMatrix.array);
for(let round=0;round<4;round++)for(const stage of GROWTH_STAGES){
  crop.setStage(stage.id);assert.equal(scene.children.length,1);assert.equal(root.children.length,9);
  meshes.forEach((m,i)=>{assert.equal(root.children[i],m);assert.equal(m.instanceMatrix.array,buffers[i]);assert(m.count<=m.instanceMatrix.count);for(let j=0;j<m.count*16;j++)assert(Number.isFinite(m.instanceMatrix.array[j]));});
}
assert.throws(()=>crop.setStage('invalid'));assert.equal(crop.stage(),'opening');
console.log('PASS: five distinct morphologies; deterministic plants; stage switch preserves motion/time; height-aware lidar; invalid IDs are atomic; 20 switches reuse all scene objects and buffers.');
for(const m of meshes){m.dispose();m.geometry.dispose();m.material.dispose();}fiber.dispose();
