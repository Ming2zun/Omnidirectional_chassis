// Uses the workspace-local validation tools; application dependencies stay locked.
process.env.PLAYWRIGHT_BROWSERS_PATH ??= '/tmp/simworld-browsers';
const {chromium}=await import('../../linux-tools/node_modules/playwright/index.mjs');
import assert from 'node:assert/strict';
import {mkdir,writeFile} from 'node:fs/promises';
const out='outputs/linux';await mkdir(out,{recursive:true});
const browser=await chromium.launch({headless:true,args:['--enable-unsafe-swiftshader']});
const page=await browser.newPage({viewport:{width:1280,height:900},deviceScaleFactor:.5});
page.setDefaultTimeout(120000);
const errors=[],warnings=[],resources=[],checks=[];
page.on('pageerror',e=>errors.push(String(e)));page.on('console',m=>{if(m.type()==='error')errors.push(m.text());if(m.type()==='warning')warnings.push(m.text())});
page.on('response',r=>{resources.push({url:r.url(),status:r.status()});if(r.status()>=400)errors.push(`${r.status()} ${r.url()}`)});
const state=()=>page.evaluate(()=>cottonSim.state());
const ok=name=>{checks.push(name);console.log('PASS',name)};
try{
await page.goto('http://127.0.0.1:3000/',{waitUntil:'networkidle',timeout:120000});
await page.waitForFunction(()=>window.cottonSim);
await page.evaluate(()=>cottonSim.pause(true));
const gpu=await page.evaluate(()=>{const g=document.querySelector('canvas').getContext('webgl2'),d=g.getExtension('WEBGL_debug_renderer_info');return {webgl:g.getParameter(g.VERSION),renderer:d&&g.getParameter(d.UNMASKED_RENDERER_WEBGL)}});
assert(gpu.webgl.includes('WebGL 2'));ok('WebGL 2 scene loaded');
for(const [id,label] of (process.env.CONTROLS_ONLY ? [] : [['orbit','全场视角'],['follow','跟随车辆'],['front','前摄像头'],['rear','后摄像头'],['left','左摄像头'],['right','右摄像头']])){
 await page.getByRole('button',{name:label,exact:true}).click();assert.equal((await state()).cameraView,id);
 await page.screenshot({path:`${out}/view-${id}.png`});ok(`view ${id}`);
}
await page.getByRole('button',{name:'全场视角',exact:true}).click();
for(const [id,label] of (process.env.CONTROLS_ONLY ? [] : [['seedling','苗期'],['squaring','蕾期'],['flowering','花期'],['boll','结铃期'],['opening','吐絮期']])){
 const before=await state();await page.locator('label.growth-option').filter({hasText:label}).click();const after=await state();assert.equal(after.growthStage,id);assert.equal(after.time,before.time);assert.equal(after.x,before.x);assert.equal(after.z,before.z);
 await page.screenshot({path:`${out}/stage-${id}.png`});ok(`stage ${id} preserves paused pose/time`);
}
await page.evaluate(()=>{cottonSim.growthStage('seedling');cottonSim.reset();cottonSim.pause(true)});
for(const [label,key,sign] of [['前进','targetRpm',1],['后退','targetRpm',-1],['左横移','targetSteer',1],['右横移','targetSteer',-1],['左旋转','targetRpm',0],['右旋转','targetRpm',0]]){
 const button=page.getByRole('button',{name:label,exact:true});await button.scrollIntoViewIfNeeded();const box=await button.boundingBox();await page.mouse.move(box.x+box.width/2,box.y+box.height/2);await page.mouse.down();const s=await state();assert(Object.values(s.wheels).some(w=>w.targetRpm!==0));if(sign)assert(Math.sign(s.wheels.fl[key])===sign);await page.mouse.up();assert(Object.values((await state()).wheels).every(w=>w.targetRpm===0));ok(`hold/release ${label}`);
}
await page.locator('canvas').focus();await page.keyboard.down('w');assert((await state()).wheels.fl.targetRpm>0);await page.keyboard.press('Space');await page.keyboard.down('w');assert.equal((await state()).wheels.fl.targetRpm,0);await page.keyboard.up('w');await page.keyboard.down('w');assert((await state()).wheels.fl.targetRpm>0);ok('emergency stop rejects held W repeat; fresh press restores');
await page.evaluate(()=>cottonSim.command({fl:{steerDeg:20,rpm:12}}));const before=await state();await page.keyboard.up('w');assert.deepEqual(await state(),before);ok('stale key release preserves API command');
for(const id of ['fl','fr','rl','rr']){await page.evaluate(()=>{cottonSim.reset();cottonSim.pause(true)});await page.evaluate(id=>cottonSim.command({[id]:{steerDeg:20,rpm:12}}),id);const s=await state();for(const [key,w] of Object.entries(s.wheels))assert.equal(w.targetRpm,key===id?12:0);ok(`independent wheel ${id}`)}
await page.evaluate(()=>{cottonSim.reset();cottonSim.pause(true);cottonSim.drive({forwardMps:1})});const start=await state();await page.getByRole('button',{name:'单步',exact:true}).click();const step=await state();assert(Math.abs(step.time-start.time-1/200)<1e-8);ok('single step 200 Hz');
await page.evaluate(()=>cottonSim.pause(false));await page.waitForFunction(()=>cottonSim.state().time>1,{timeout:120000});await page.evaluate(()=>cottonSim.pause(true));const end=await state();assert(end.z<start.z);ok('real animation advances dynamics and moves vehicle');
await page.waitForTimeout(300);assert.deepEqual(await state(),end);ok('pause freezes state');assert.equal(end.sensorsStreaming,false);
await page.evaluate(()=>{cottonSim.reset();cottonSim.view('follow')});
assert.deepEqual(errors,[]);ok('no browser errors or HTTP failures');
await writeFile(`${out}/browser-report.json`,JSON.stringify({gpu,checks,errors,warnings,resources},null,2));
}finally{await browser.close()}
