import test from 'node:test';
import assert from 'node:assert/strict';
import { setupHardwarePanel } from '../hardwarePanel.js';

test('drag mode exposes explicit Run; standby is one click, updates fields and honors fault blocking',async t=>{
  const keys=['document','window','WebSocket','location','setInterval'];
  const old=Object.fromEntries(keys.map(key=>[key,globalThis[key]]));
  class Field extends EventTarget {
    constructor(){super();this._value='';}
    get value(){return this._value;}set value(value){this._value=String(value);}
    get valueAsNumber(){return Number(this.value);}checkValidity(){return true;}
  }
  const fields=new Map();const el=id=>{if(!fields.has(id))fields.set(id,new Field());return fields.get(id);};
  globalThis.window=new EventTarget();globalThis.document={getElementById:el,body:{classList:{toggle(){}}}};
  globalThis.location={protocol:'http:',host:'offline.test'};globalThis.setInterval=()=>0;
  const sent=[];let socket;
  class FakeSocket extends EventTarget {
    static OPEN=1;
    constructor(){super();this.readyState=1;socket=this;}
    send(raw){const msg=JSON.parse(raw);sent.push(msg);queueMicrotask(()=>this.emit({type:'result',id:msg.id,ok:true,data:{deviceFaults:[]}}));}
    emit(data){const event=new Event('message');Object.defineProperty(event,'data',{value:JSON.stringify(data)});this.dispatchEvent(event);}
  }
  globalThis.WebSocket=FakeSocket;
  t.after(()=>{for(const key of keys)globalThis[key]=old[key];});
  el('hardwareMode').value='drag';el('hardwareSpeed').value='20';setupHardwarePanel();
  const state={type:'state',connected:true,available:true,updatedAt:Date.now(),running:false,deviceFaults:[],xyz_mm:[10,20,300],samples:Array.from({length:6},(_,i)=>({id:i+1,angle:0,status:0,voltage:7,temperature:30}))};
  socket.emit(state);assert.equal(el('hardwareRun').hidden,false);assert.equal(el('hardwareRun').disabled,false);
  assert.equal(el('hardwareX').readOnly,true);assert.equal(sent.length,0);
  ['X','Y','Z'].forEach((axis,i)=>{el(`hardware${axis}`).value=[100,50,350][i];});
  el('hardwareRun').dispatchEvent(new Event('click'));await new Promise(setImmediate);
  assert.equal(sent.length,1);assert.equal(sent[0].op,'run_xyz');assert.deepEqual(sent[0].args.target_xyz_mm,[100,50,350]);assert.equal(sent[0].args.continuous,undefined);
  el('hardwareSpeed').value='12';el('hardwareStandby').dispatchEvent(new Event('click'));await new Promise(setImmediate);
  assert.equal(sent.length,2);assert.equal(sent[1].op,'standby');assert.deepEqual(sent[1].args,{speed_deg_s:12});
  assert.equal(el('hardwareMode').value,'angles');assert.deepEqual(Array.from({length:6},(_,i)=>el(`hw-target-${i+1}`).valueAsNumber),[0,90,-90,-90,0,0]);
  socket.emit({...state,deviceFaults:[{id:3,code:32,message:'3号负载过载'}],error:'3号负载过载'});
  assert.equal(el('hardwareStandby').disabled,true);assert.equal(el('hardwareStop').disabled,false);assert.match(el('hardwareStatus').textContent,/过载/);
});
