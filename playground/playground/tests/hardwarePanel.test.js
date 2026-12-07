import test from 'node:test';
import assert from 'node:assert/strict';
import { setupHardwarePanel } from '../hardwarePanel.js';

test('drag mode exposes explicit Run; standby is one click, updates fields and honors fault blocking',async t=>{
  const keys=['document','window','WebSocket','location','setInterval'];
  const old=Object.fromEntries(keys.map(key=>[key,globalThis[key]]));
  class Field extends EventTarget {
    constructor(){super();this._value='';this.dataset={};this.complete=true;}
    get value(){return this._value;}set value(value){this._value=String(value);}
    get valueAsNumber(){return Number(this.value);}checkValidity(){return true;}
    setAttribute(name,value){this[name]=value;}
    getAttribute(name){return this[name];}
    removeAttribute(name){delete this[name];}
  }
  const fields=new Map();const el=id=>{if(!fields.has(id))fields.set(id,new Field());return fields.get(id);};
  globalThis.window=new EventTarget();globalThis.document=Object.assign(new EventTarget(),{getElementById:el,body:{classList:{toggle(){}}}});
  globalThis.location={protocol:'http:',host:'offline.test'};globalThis.setInterval=()=>0;
  const sent=[];const heartbeats=[];let socket;
  const baseline=Array.from({length:6},(_,i)=>({id:i+1,P:32,I:i===3?32:0,D:32}));
  let pidRows=structuredClone(baseline);
  const pid=()=>({rows:structuredClone(pidRows),baseline:structuredClone(baseline),verified:true});
  class FakeSocket extends EventTarget {
    static OPEN=1;
    constructor(){super();this.readyState=1;socket=this;}
    send(raw){const msg=JSON.parse(raw);if(msg.op==='heartbeat'){heartbeats.push(msg);return;}sent.push(msg);if(msg.op==='pid_set')pidRows.forEach(row=>Object.assign(row,msg.args));if(msg.op==='pid_restore')pidRows=structuredClone(baseline);const data={deviceFaults:[],...(msg.op.startsWith('pid_')?{pid:pid()}: {})};queueMicrotask(()=>this.emit({type:'result',id:msg.id,ok:true,data}));}
    emit(data){const event=new Event('message');Object.defineProperty(event,'data',{value:JSON.stringify(data)});this.dispatchEvent(event);}
  }
  globalThis.WebSocket=FakeSocket;
  t.after(()=>{for(const key of keys)globalThis[key]=old[key];});
  el('hardwareMode').value='drag';el('hardwareSpeed').value='20';el('actTrialSpeed').value='5';setupHardwarePanel();
  const state={type:'state',connected:true,available:true,updatedAt:Date.now(),running:false,deviceFaults:[],pid:pid(),xyz_mm:[10,20,300],samples:Array.from({length:6},(_,i)=>({id:i+1,angle:0,status:0,voltage:7,temperature:30}))};
  socket.emit(state);assert.equal(el('hardwareRun').hidden,false);assert.equal(el('hardwareRun').disabled,false);
  assert.equal(el('hardwareSpeed').max,'300');assert.equal(el('hardwareSpeed').hidden,true);assert.equal(el('hardwareDragSpeeds').hidden,false);
  assert.equal(el('hardwareSpeed').value,'200');assert.equal(el('hardwareDragSpeed200')['aria-pressed'],'true');
  assert.equal(el('hardwareX').readOnly,true);assert.equal(sent.length,0);
  ['X','Y','Z'].forEach((axis,i)=>{el(`hardware${axis}`).value=[100,50,350][i];});
  el('hardwareDragSpeed100').dispatchEvent(new Event('click'));assert.equal(el('hardwareSpeed').value,'100');assert.equal(sent.length,0);
  el('hardwareDragSpeed300').dispatchEvent(new Event('click'));assert.equal(el('hardwareSpeed').value,'300');assert.equal(sent.length,0);
  el('hardwareRun').dispatchEvent(new Event('click'));await new Promise(setImmediate);
  assert.equal(sent.length,1);assert.equal(sent[0].op,'run_xyz');assert.deepEqual(sent[0].args.target_xyz_mm,[100,50,350]);assert.equal(sent[0].args.continuous,undefined);
  assert.equal(sent[0].args.speed_mm_s,300);assert.equal(sent[0].args.joint_speed_cap_deg_s,180);
  el('hardwareMode').value='xyz';el('hardwareMode').dispatchEvent(new Event('change'));
  assert.equal(el('hardwareSpeed').max,'60');assert.equal(el('hardwareSpeed').value,'60');
  assert.equal(el('hardwareDragSpeeds').hidden,true);assert.equal(el('hardwareSpeed').hidden,false);
  el('hardwareMode').value='drag';el('hardwareMode').dispatchEvent(new Event('change'));
  assert.equal(el('hardwareSpeed').value,'300');el('hardwareStandby').dispatchEvent(new Event('click'));await new Promise(setImmediate);
  assert.equal(sent.at(-1).op,'standby');assert.equal(sent.at(-1).args.speed_deg_s,60);assert.equal(el('hardwareSpeed').max,'60');
  el('hardwareSpeed').value='12';el('hardwareStandby').dispatchEvent(new Event('click'));await new Promise(setImmediate);
  assert.equal(sent.length,3);assert.equal(sent[2].op,'standby');assert.deepEqual(sent[2].args,{speed_deg_s:12});
  assert.equal(el('hardwareMode').value,'angles');assert.deepEqual(Array.from({length:6},(_,i)=>el(`hw-target-${i+1}`).valueAsNumber),[0,90,-90,-90,0,0]);
  assert.equal(el('hardwarePidP').value,'32');assert.equal(el('hardwarePidI').value,'');assert.equal(el('hardwarePidI').placeholder,'各机不同');
  el('hardwarePidI').value='-1';el('hardwarePidApply').dispatchEvent(new Event('click'));assert.equal(sent.length,3);assert.match(el('hardwarePidStatus').textContent,/整数/);
  el('hardwarePidI').value='2';el('hardwarePidApply').dispatchEvent(new Event('click'));await new Promise(setImmediate);
  assert.equal(sent.at(-1).op,'pid_set');assert.deepEqual(sent.at(-1).args,{P:32,I:2,D:32});assert.match(el('hardwarePidStatus').textContent,/逐个读回/);
  el('hardwarePidRead').dispatchEvent(new Event('click'));await new Promise(setImmediate);assert.equal(sent.at(-1).op,'pid_read');
  el('hardwarePidRestore').dispatchEvent(new Event('click'));await new Promise(setImmediate);assert.equal(sent.at(-1).op,'pid_restore');assert.equal(el('hardwarePidI').value,'');
  assert.equal(sent.slice(3).some(msg=>['run','run_xyz','standby'].includes(msg.op)),false);
  socket.emit({...state,deviceFaults:[{id:3,code:32,message:'3号负载过载'}],error:'3号负载过载'});
  assert.equal(el('hardwareStandby').disabled,true);assert.equal(el('hardwareStop').disabled,false);assert.match(el('hardwareStatus').textContent,/过载/);
  assert.equal(el('hardwarePidApply').disabled,true);assert.equal(el('hardwarePidRestore').disabled,false);
  const sentBeforeComparison = sent.length;
  el('hardwareMode').value='teleop';
  el('hardwareMode').dispatchEvent(new Event('change'));
  assert.equal(heartbeats.at(-1).observeLeader,true);
  assert.equal(el('hardwareJointMode').hidden,true);
  assert.equal(el('hardwareTeleopMode').hidden,false);
  assert.equal(el('teleopStart').disabled,true);
  const now=Date.now();
  socket.emit({...state,owned:true,updatedAt:now,leaderView:{updatedAt:now,
    samples:Array.from({length:6},(_,i)=>({ id:i+7, position:2150 }))}});
  assert.equal(el('teleopLeaderAngle0').textContent,'-8.96°');
  assert.equal(el('teleopFollowerAngle0').textContent,'0.00°');
  assert.equal(el('teleopStart').disabled,false);
  el('teleopDirection0').value='-1';
  el('teleopDirection0').dispatchEvent(new Event('change'));
  assert.equal(el('teleopLeaderAngle0').textContent,'8.96°');
  el('hardwareMode').value='angles';
  el('hardwareMode').dispatchEvent(new Event('change'));
  assert.equal(heartbeats.at(-1).observeLeader,false);
  assert.equal(el('hardwareTeleopMode').hidden,true);
  assert.equal(sent.length,sentBeforeComparison);

  el('hardwareMode').value='teleop';
  el('hardwareMode').dispatchEvent(new Event('change'));
  socket.emit({...state,owned:true,teleop:{phase:'active'}});
  assert.match(el('teleopStatus').textContent,/跟随中/);
  socket.emit({...state,actWarm:true,actReady:true,actCamera:{fps:25,frame:7,token:'t',ready:true}});
  assert.equal(el('actInferenceViews').hidden,false);
  assert.match(el('actInferenceFront').src,/kind=act/);
  assert.equal(el('actInferenceClose').hidden,false);
  assert.match(el('actInferenceStart').textContent,/复用/);
  socket.emit({...state,actWarm:false});
  assert.equal(el('actInferenceViews').hidden,true);
  assert.equal(el('actInferenceClose').hidden,true);
  socket.readyState=3;
  const timeout=globalThis.setTimeout;
  try {
    globalThis.setTimeout=()=>0; // No reconnect in this offline fixture.
    socket.dispatchEvent(new Event('close'));
  } finally { globalThis.setTimeout=timeout; }
  assert.doesNotMatch(el('teleopStatus').textContent,/跟随中/);
  assert.equal(el('connectRealRobot').textContent,'连接机械臂');
  assert.match(el('hardwareStatus').textContent,/本地连接断开/);
});
