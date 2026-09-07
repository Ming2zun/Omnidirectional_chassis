import test from 'node:test';
import assert from 'node:assert/strict';
import {createRemoteClient} from './app/remote-client.mjs';

test('remote controls wait for a matching state and recover after stale state',()=>{
 const saved=Object.fromEntries(['WebSocket','location','setInterval','clearInterval','performance'].map(k=>[k,globalThis[k]]));
 let socket,heartbeat,now=10,status,state;
 class Socket {
  readyState=1;bufferedAmount=0;sent=[];
  constructor(){socket=this}
  send(data){this.sent.push(JSON.parse(data))}
  close(){}
  receive(m){this.onmessage({data:JSON.stringify(m)})}
 }
 Object.assign(globalThis,{WebSocket:Socket,location:{hostname:'127.0.0.1'},setInterval:fn=>(heartbeat=fn,1),clearInterval:()=>{},performance:{now:()=>now}});
 let client;
 try{
  client=createRemoteClient(m=>state=m.state,()=>{},s=>status=s);
  socket.receive({type:'hello',session:'current'});
  assert.equal(status.connected,false);
  assert.throws(()=>client.command({action:'drive'}),/未连接/);
  socket.receive({type:'state',session:'old',state:{x:0}});
  assert.equal(state,undefined);
  socket.receive({type:'state',session:'current',state:{x:12,owner:'ros'}});
  assert.equal(state.x,12);assert.equal(status.connected,true);
  assert.equal(socket.sent.length,0,'joining must not reset or take over the vehicle');
  now+=1001;heartbeat();assert.equal(status.connected,false);
  assert.throws(()=>client.command({action:'drive'}),/未连接/);
  socket.receive({type:'state',session:'current',state:{x:15,owner:'ros'}});
  assert.equal(status.connected,true);assert.equal(state.x,15);
  client.command({action:'stop'});assert.equal(socket.sent[0].session,'current');
 }finally{client?.dispose();for(const [k,v] of Object.entries(saved)){if(v===undefined)delete globalThis[k];else globalThis[k]=v}}
});
