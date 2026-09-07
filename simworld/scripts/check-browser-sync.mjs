process.env.PLAYWRIGHT_BROWSERS_PATH ??= '/tmp/simworld-browsers';
const {chromium}=await import('../../linux-tools/node_modules/playwright/index.mjs');
import assert from 'node:assert/strict';
import {poseENU} from '../runtime/sensors.mjs';
import {readFile,writeFile,mkdir} from 'node:fs/promises';
await mkdir('outputs/linux',{recursive:true});
const mode=process.argv[2]??'ros';
const browser=await chromium.launch({headless:true,args:['--enable-unsafe-swiftshader']});
const page=await browser.newPage({viewport:{width:1000,height:700},deviceScaleFactor:.5});
const errors=[];page.on('pageerror',e=>errors.push(String(e)));
const checks=[];
try{
 const response=await page.request.get('http://127.0.0.1:3000/api/runtime');
 assert.equal((await response.json()).mode,mode);assert.equal(response.headers()['cache-control'],'no-store');
 for(let i=0;i<(mode==='ros'?2:1);i++){
  await page.goto('http://127.0.0.1:3000/',{waitUntil:'domcontentloaded'});
  await page.waitForFunction(mode=>window.cottonSim&&(mode==='ros'?cottonSim.state().bridgeConnected:true),mode,{timeout:90000});
  const state=await page.evaluate(()=>cottonSim.state());
  assert.equal(state.remote,mode==='ros');
  if(mode==='ros'){
   const pose=JSON.parse(await readFile('/tmp/late-browser-pose.json','utf8'));
   assert.equal(state.owner,'ros');assert.equal(state.paused,true);
   const {position}=poseENU(state);
   assert(Math.hypot(position[0]-pose.x,position[1]-pose.y)<.01,JSON.stringify({state,pose}));
  }
  checks.push({visit:i,...state});
 }
 assert.deepEqual(errors,[]);
 await writeFile(`outputs/linux/browser-sync-${mode}.json`,JSON.stringify({mode,checks,errors},null,2));
 console.log('PASS',mode,checks.map(s=>({remote:s.remote,x:s.x,z:s.z,owner:s.owner,resetId:s.resetId})));
}finally{await browser.close()}
