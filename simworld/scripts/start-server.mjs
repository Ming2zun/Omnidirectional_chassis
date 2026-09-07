import {spawn} from 'node:child_process';
import {existsSync} from 'node:fs';
import net from 'node:net';
import {setTimeout as delay} from 'node:timers/promises';

const url='http://127.0.0.1:3000/';
const args=process.argv.slice(2);
if(args.some(arg=>!['--status','--build'].includes(arg)) || args.length>1){
  console.error('用法：./start.sh [--status | --build]');
  process.exit(1);
}
const available=await new Promise((resolve,reject)=>{
  const probe=net.createServer();
  probe.once('error',error=>error.code==='EADDRINUSE'?resolve(false):reject(error));
  probe.listen(3000,'127.0.0.1',()=>probe.close(()=>resolve(true)));
}).catch(error=>{console.error(`无法检查端口：${error.message}`);process.exit(1)});
if(!available){
  let healthy=false;
  try{const response=await fetch(url,{signal:AbortSignal.timeout(3000)});healthy=response.ok&&(await response.text()).includes('棉田')}catch{}
  console.log(healthy?`[运行中] 棉田仿真页面可访问：${url}`:'[端口占用] 3000 端口已被使用，但未确认棉田仿真页面正常。');
  if(!args.includes('--status')) console.log('未重复启动。请在原服务终端按 Ctrl+C 停止后再启动。');
  process.exit(healthy?0:1);
}
if(args.includes('--status')){console.log('[未启动] 棉田仿真服务未运行。运行 ./start.sh 启动。');process.exit(0)}
if(!existsSync('node_modules/.bin/vinext')){console.error('缺少依赖，请按 LINUX.md 安装依赖后重试。');process.exit(1)}
let child,stopping=false,forceTimer;
function stop(signal='SIGTERM'){
  if(stopping)return;
  stopping=true;
  console.log('\n[停止中] 正在关闭服务…');
  if(child?.pid){
    try{process.kill(-child.pid,signal)}catch{}
    forceTimer=setTimeout(()=>{try{process.kill(-child.pid,'SIGKILL')}catch{}},5000);
    forceTimer.unref();
  }
}
process.on('SIGINT',()=>stop());process.on('SIGTERM',()=>stop());
function run(commandArgs,command='pnpm'){
  child=spawn(command,commandArgs,{stdio:'inherit',detached:true});
  return new Promise(resolve=>{
    child.once('error',error=>{console.error(error.message);resolve(1)});
    child.once('exit',code=>{clearTimeout(forceTimer);child=undefined;resolve(stopping?0:(code??1))});
  });
}
if(args.includes('--build') || !existsSync('dist/server/index.js')){
  console.log('[构建中] 正在生成生产页面…');
  const result=await run(['build']);
  if(result || stopping)process.exit(result);
}
console.log('[启动中] 等待服务响应…');
const finished=run(['node_modules/vinext/dist/cli.js','start','--hostname','127.0.0.1','--port','3000'],process.execPath);
let ready=false,timedOut=false;
for(let i=0;i<120 && child && !stopping;i++){
  try{
    const response=await fetch(url,{signal:AbortSignal.timeout(1000)});
    if(response.ok && (await response.text()).includes('棉田')){ready=true;break}
  }catch{}
  await delay(250);
}
if(ready && child && !stopping){
  console.log(`\n[模式] ${process.env.COTTON_SIM_MODE==='ros'?'ROS 共享仿真：网页与 RViz 使用同一辆车':'独立网页仿真'}\n[已启动] ${url}\n保持此终端运行，按 Ctrl+C 停止服务。\n另一个终端运行 ./start.sh --status 可查看状态。\n`);
}else if(child && !stopping){timedOut=true;console.error('[启动失败] 页面未能在等待时间内正常响应。');stop()}
const result=await finished;
console.log(stopping?'[已停止] 服务已关闭。':`[已退出] 服务退出，状态码 ${result}。`);
process.exit(timedOut?1:(ready || stopping?result:1));
