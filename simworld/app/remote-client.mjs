export function createRemoteClient(onState,onConfig,onStatus){
 let socket,closed=false,retry,session,lastState=0,held=null,connected=false,seq=0;
 const url=`ws://${location.hostname||'127.0.0.1'}:8765/browser`;
 function send(command){
  if(!connected||!session||socket.readyState!==1)throw Error('ROS 仿真核心未连接');
  if(socket.bufferedAmount>65536)throw Error('控制连接拥塞，已停止续发');
  socket.send(JSON.stringify({...command,session,seq:++seq,sentMs:Date.now()}));
 }
 function command(c,persistent=false){held=null;send(c);if(persistent)held=c}
 function connect(){
  socket=new WebSocket(url);
  socket.onmessage=e=>{
   const m=JSON.parse(e.data);
   if(m.type==='hello'){session=m.session;connected=false;lastState=0;held=null;onConfig(m);onStatus({connected:false,error:'等待车辆状态'})}
   else if(m.type==='state'&&session&&m.session===session){lastState=performance.now();if(!connected){connected=true;onStatus({connected:true,error:''})}onState(m);if(m.state.owner!=='manual'||m.state.estop||m.state.paused)held=null}
   else if(m.type==='ack'&&m.source==='manual'&&!m.ok){held=null;onStatus({connected,error:m.error})}
   else if(m.type==='offline'){connected=false;held=null;onStatus({connected:false,error:'仿真核心离线'})}
  };
  socket.onclose=()=>{connected=false;session=null;held=null;onStatus({connected:false,error:'ROS 桥接离线'});if(!closed)retry=setTimeout(connect,1000)};
  socket.onerror=()=>{};
 }
 const heartbeat=setInterval(()=>{
  if(connected&&lastState&&performance.now()-lastState>1000){connected=false;held=null;onStatus({connected:false,error:'状态接收超时'})}
  if(held)try{send(held)}catch(e){held=null;onStatus({connected:false,error:e.message})}
 },100);
 connect();
 return {command,get session(){return session},dispose(){closed=true;held=null;clearInterval(heartbeat);clearTimeout(retry);socket.close()}};
}
