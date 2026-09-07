"use client";
import {useEffect,useRef,useState} from 'react';
import {Eye,EyeOff} from 'lucide-react';
import {Slider} from '@/components/ui/slider';
import {RadioGroup,RadioGroupItem} from '@/components/ui/radio-group';

import {GROWTH_STAGES,DEFAULT_GROWTH_STAGE,getGrowthStage} from './growth-stages.mjs';
import {WHEEL_LAYOUT,VEHICLE} from './vehicle-config.mjs';
import {createWorld} from './world';

const emptyWheel={steer:0,rpm:0,targetSteer:0,targetRpm:0};
const views=[['orbit','全场视角'],['follow','跟随车辆'],['front','前摄像头'],['rear','后摄像头'],['left','左摄像头'],['right','右摄像头']];
function WheelCard({definition,wheel,enabled,apply}:{definition:any;wheel:any;enabled:boolean;apply:(patch:any)=>void}){
 const [angle,setAngle]=useState('0'),[rpm,setRpm]=useState('0'),[error,setError]=useState('');
 useEffect(()=>{setAngle((wheel.targetSteer*180/Math.PI).toFixed(1));setRpm(wheel.targetRpm.toFixed(1));},[wheel.targetSteer,wheel.targetRpm]);
 return <form className={'wheel-card '+(enabled?'editable':'')} onSubmit={e=>{e.preventDefault();try{if(angle.trim()===''||rpm.trim()==='')throw Error('请填写转角和转速');apply({[definition.id]:{steerDeg:Number(angle),rpm:Number(rpm)}});setError('')}catch(e){setError(String(e))}}}>
  <div className="wheel-card-title"><b>{definition.name}</b><span>{definition.id.toUpperCase()}</span></div>
  <div className="wheel-fields"><label>转角 °<input aria-label={definition.name+'目标转角'} type="number" min={-VEHICLE.maxSteerDeg} max={VEHICLE.maxSteerDeg} step="0.1" required disabled={!enabled} value={angle} onChange={e=>setAngle(e.target.value)}/></label><label>转速 rpm<input aria-label={definition.name+'目标转速'} type="number" min={-VEHICLE.maxRpm} max={VEHICLE.maxRpm} step="0.1" required disabled={!enabled} value={rpm} onChange={e=>setRpm(e.target.value)}/></label></div>
  <div className="wheel-actual">实际 <span>{(wheel.steer*180/Math.PI).toFixed(1)}°</span><span>{wheel.rpm.toFixed(1)} rpm</span></div>
  {enabled&&<button type="submit">应用此轮</button>}{error&&<p role="alert" className="wheel-error">{error}</p>}
 </form>;
}
export default function Home(){
 const mount=useRef<HTMLDivElement>(null),sim=useRef<any>(null);
 const [interfaceHidden,setInterfaceHidden]=useState(false);
 const [ready,setReady]=useState(false),[error,setError]=useState(''),[speed,setSpeed]=useState(1.5);
 const [tele,setTele]=useState<any>({x:0,z:0,yaw:0,v:0,lateral:0,w:0,time:0,collision:false,wheels:{},paused:false,auto:false,cameraView:'follow',controlMode:'coordinated',steeringReady:true});
 const [command,setCommand]=useState('{"action":"wheels","wheels":{"fl":{"steerDeg":20,"rpm":15}}}'),[reply,setReply]=useState('等待控制指令');
 useEffect(()=>{
  const abort=new AbortController();let world:any;
  async function start(){
   try{
    const response=await fetch('/api/runtime',{cache:'no-store',signal:abort.signal});
    if(!response.ok)throw Error('无法读取服务运行模式，请刷新重试');
    const config:unknown=await response.json();
    if(!config||typeof config!=='object'||!('mode' in config))throw Error('服务运行模式无效');
    const {mode}=config;
    if(mode!=='ros'&&mode!=='standalone')throw Error('服务运行模式无效');
    if(abort.signal.aborted||!mount.current)return;
    const remote=mode==='ros'||new URLSearchParams(window.location.search).get('ros')==='1';
    let quality='high';
    try{if(localStorage.getItem('cottonSim.renderQuality')==='low')quality='low'}catch{}
    world=createWorld(mount.current,setTele,{remote,quality});sim.current=world;setReady(true);
   }catch(e){if(!abort.signal.aborted)setError(String(e))}
  }
  void start();
  return()=>{abort.abort();world?.dispose()};
 },[]);
 const stage=getGrowthStage(tele.growthStage??DEFAULT_GROWTH_STAGE);
 const execute=(fn:()=>void)=>{try{fn();setReply('指令已执行')}catch(e){setReply('指令错误：'+String(e))}};
 const runCommand=()=>execute(()=>{
  const c=JSON.parse(command);
  switch(c.action){
   case 'wheels':sim.current.command(c.wheels);break;
   case 'drive':sim.current.drive({forwardMps:c.forwardMps??0,leftMps:c.leftMps??0,yawRate:c.yawRate??0});break;
   case 'stage':sim.current.growthStage(c.stage);break;
   case 'reset':sim.current.reset();break;
   case 'stop':sim.current.stop();break;
   case 'emergencyStop':sim.current.emergencyStop();break;
   case 'step':sim.current.pause(true);sim.current.step();break;
   default:throw Error('action 可用 wheels、drive、stage、reset、stop、emergencyStop、step');
  }
 });
 const download=()=>{const u=URL.createObjectURL(new Blob([JSON.stringify(sim.current.state(),null,2)],{type:'application/json'}));const a=document.createElement('a');a.href=u;a.download='four-wheel-vehicle-state.json';a.click();setTimeout(()=>URL.revokeObjectURL(u),1000)};
 const setQuality=(value:string)=>{
  sim.current?.quality(value);
  try{localStorage.setItem('cottonSim.renderQuality',value)}catch{}
 };
 const independent=tele.controlMode==='independent';
 const controlReady=ready&&(!tele.remote||tele.bridgeConnected);
 // Focus the new motion button before driving: the previous button's blur stops the old command.
 const actions=[['前进',{forwardMps:speed}],['后退',{forwardMps:-speed}],['左横移',{leftMps:speed}],['右横移',{leftMps:-speed}],['左旋转',{yawRate:.5}],['右旋转',{yawRate:-.5}],['左转弯',{forwardMps:speed,yawRate:.3}],['右转弯',{forwardMps:speed,yawRate:-.3}]] as const;
 return <main className={'app-shell'+(interfaceHidden?' interface-hidden':'')}>
 <button type="button" className="interface-toggle" aria-label={interfaceHidden?'显示操作界面':'隐藏操作界面'} title={interfaceHidden?'显示操作界面':'隐藏操作界面'} aria-pressed={interfaceHidden} onClick={()=>setInterfaceHidden(hidden=>!hidden)}>
  {interfaceHidden?<Eye size={22} aria-hidden="true"/>:<EyeOff size={22} aria-hidden="true"/>}
 </button>
 <header className="topbar"><div className="brand"><div className="brand-icon">田</div><div><h1>棉田<span> / </span>自动驾驶试验场</h1><p>COTTON FIELD LAB · 4WS / 4WD</p></div></div><div className="top-status"><i className={controlReady?'live':''}/>{error?'加载失败':!ready?'载入场景中':tele.remote?(tele.bridgeConnected?'ROS 仿真已同步':'等待 ROS 状态同步'):'独立仿真已就绪'}</div></header>
 <div className="workspace"><section className="viewport" aria-label="三维棉田驾驶场景"><div ref={mount} className="scene"/>
 <div className="scene-tools"><div className="scene-label"><span className="eyebrow">试验地块 A</span><h2>{stage.name} · 棉花农场</h2><p>{stage.features}</p></div>
 <div className="camera-toolbar" role="group" aria-label="切换视角"><span className="camera-toolbar-title">切换视角</span><div className="camera-buttons">{views.map(([id,label])=><button type="button" key={id} disabled={!ready} aria-pressed={tele.cameraView===id} className={tele.cameraView===id?'selected':''} onClick={()=>sim.current?.view(id)}>{label}</button>)}</div></div>
 <div className="quality-toolbar" role="group" aria-label="渲染画质"><span>画质</span>{[['high','高画质'],['low','低画质']].map(([id,label])=><button type="button" key={id} disabled={!ready} aria-pressed={(tele.graphicsQuality??'high')===id} onClick={()=>setQuality(id)}>{label}</button>)}</div></div>
 {error&&<div className="error">无法启动 3D 场景：{error}</div>}
 <div className="scene-bottom"><p>W/S 前后 · A/D 旋转 · Q/E 横移 · 空格急停<br/>全场视角下拖动旋转、滚轮缩放</p></div>
 <div className="hud"><div><small>车速</small><strong>{Math.hypot(tele.v,tele.lateral).toFixed(2)}<em>m/s</em></strong></div><div><small>仿真时间</small><strong>{tele.time.toFixed(1)}<em>s</em></strong></div><div className={tele.collision?'warning':''}><small>车辆状态</small><strong className="status-word">{tele.collision?'接触障碍':tele.paused?'已暂停':!tele.steeringReady&&(tele.remote||!independent)?'转向对齐中':'正常'}</strong></div></div>
 </section>
 <aside className="control-panel">
 {tele.remote&&<section><div className="section-heading"><h2>ROS 2</h2><span className="tag">{tele.bridgeConnected?'已连接':'未连接'}</span></div><p className="muted">控制权：{tele.owner==='ros'?'ROS':'手动'}{tele.estop?' · 急停锁定':''}</p><div className="transport"><button disabled={!tele.bridgeConnected} onClick={()=>execute(()=>sim.current.owner('manual'))}>手动接管</button><button disabled={!tele.bridgeConnected} onClick={()=>execute(()=>sim.current.owner('ros'))}>ROS 控制</button><button disabled={!tele.bridgeConnected||!tele.estop} onClick={()=>execute(()=>sim.current.clearEmergency())}>解除急停</button></div>{tele.bridgeError&&<p role="alert">{tele.bridgeError}</p>}</section>}

 <section className="growth-panel"><div className="section-heading"><h2 id="growth-heading">♧ 棉花生长阶段</h2><span className="tag">{String(GROWTH_STAGES.indexOf(stage)+1).padStart(2,'0')} / 05</span></div><RadioGroup aria-labelledby="growth-heading" className="growth-options" value={stage.id} onValueChange={v=>{if(typeof v==='string')execute(()=>sim.current.growthStage(v))}} disabled={!controlReady}>{GROWTH_STAGES.map((s,i)=><label key={s.id} className={'growth-option '+(stage.id===s.id?'chosen':'')}><RadioGroupItem className="growth-radio" value={s.id} aria-label={s.name}/><span className="growth-number">{String(i+1).padStart(2,'0')}</span><span>{s.name}</span></label>)}</RadioGroup><div className="growth-description" aria-live="polite"><span>场景株高 <b>{stage.height[0].toFixed(2)}–{stage.height[1].toFixed(2)} m</b></span></div></section>
 <section><div className="section-heading"><h2>↗ 四轮独立控制</h2><span className="tag">±90° / ±60 RPM</span></div><p className="muted">转角正值向左，转速正值沿车轮朝向前进。</p>
 <div className="transport"><button className="primary" disabled={!controlReady} onClick={()=>sim.current.pause(!tele.paused)}>{tele.paused?'▶ 继续':'Ⅱ 暂停'}</button><button disabled={!controlReady} onClick={()=>sim.current.reset()}>↺ 重置</button><button disabled={!controlReady} onClick={()=>{sim.current.pause(true);sim.current.step()}}>单步</button></div>
 <RadioGroup aria-label="车辆控制模式" className="control-modes" value={independent?'independent':'coordinated'} onValueChange={v=>sim.current?.mode(v)} disabled={!controlReady}>{[['coordinated','协调驾驶'],['independent','单轮调试']].map(([id,name])=><label key={id} className={(independent=== (id==='independent'))?'active':''}><RadioGroupItem className="mode-radio" value={id}/>{name}</label>)}</RadioGroup>
 {!independent&&<div className="coordinated-controls"><div className="slider-label"><label id="speed-label">目标平移速度</label><b>{speed.toFixed(1)} m/s</b></div><Slider aria-labelledby="speed-label" min={.3} max={3} step={.1} value={[speed]} onValueChange={v=>{const n=Array.isArray(v)?v[0]:v;setSpeed(n);sim.current?.speed(n)}}/><div className="motion-grid">{actions.map(([label,twist])=><button key={label} disabled={!controlReady} onPointerDown={e=>{e.currentTarget.focus();e.currentTarget.setPointerCapture(e.pointerId);sim.current.drive(twist)}} onPointerUp={()=>sim.current.stop()} onPointerCancel={()=>sim.current.stop()} onLostPointerCapture={()=>sim.current.stop()} onKeyDown={e=>{if((e.key===' '||e.key==='Enter')&&!e.repeat){e.preventDefault();sim.current.drive(twist)}}} onKeyUp={e=>{if(e.key===' '||e.key==='Enter'){e.preventDefault();sim.current.stop()}}} onBlur={()=>sim.current.stop()}>{label}</button>)}</div><button className={'auto-button '+(tele.auto?'active':'')} disabled={!controlReady} onClick={()=>sim.current.autopilot(!tele.auto)}>{tele.auto?'结束沿行演示':'启动沿行演示'}</button></div>}
 <div className="wheel-cards">{WHEEL_LAYOUT.map(def=><WheelCard key={def.id} definition={def} wheel={tele.wheels[def.id]??emptyWheel} enabled={controlReady&&independent} apply={p=>sim.current.command(p)}/>)}</div>
 <div className="stop-controls"><button disabled={!controlReady} onClick={()=>sim.current.stop()}>减速停车</button><button className="emergency" disabled={!controlReady} onClick={()=>sim.current.emergencyStop()}>■ 急停全部车轮</button></div><p className="muted wheel-note">按住行驶，松开停车；单轮应用仅修改当前轮。</p>
 </section>
 <section><div className="section-heading"><h2>◎ 传感器</h2><span className="tag">{tele.sensorsStreaming?'数据发布中':'未输出数据'}</span></div><p className="muted">双 RTK · 六轴 IMU · 四向相机 · 36 线雷达</p></section>
 <section><div className="section-heading"><h2>⌘ 代码控制</h2><button className="text-button" disabled={!controlReady} onClick={download}>车辆状态 ↓</button></div><textarea aria-label="JSON 控制指令" spellCheck={false} value={command} onChange={e=>setCommand(e.target.value)}/><button className="execute" disabled={!controlReady} onClick={runCommand}>执行 JSON 指令 <span>↵</span></button><output className="command-output">{reply}</output></section>
 </aside></div><footer><span>● 棉田行间驾驶实验</span><span>4WS / 4WD</span></footer>
 </main>;
}
