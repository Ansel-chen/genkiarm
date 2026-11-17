import test from 'node:test';import assert from 'node:assert/strict';
import {createCartesianFollower} from '../cartesianFollower.js';
import {keyboardDirection,advanceKeyboardTarget} from '../keyboardCartesianControls.js';
const delay=ms=>new Promise(r=>setTimeout(r,ms));
test('WASD and arrows map to Base XYZ; diagonals preserve requested speed',()=>{
 assert.deepEqual(keyboardDirection(new Set(['w'])),[1,0,0]);assert.deepEqual(keyboardDirection(new Set(['a'])),[0,1,0]);assert.deepEqual(keyboardDirection(new Set(['ArrowUp'])),[0,0,1]);
 assert.deepEqual(keyboardDirection(new Set(['s','d','ArrowDown'])),Array(3).fill(-1/Math.sqrt(3)));
 assert.deepEqual(keyboardDirection(new Set(['w','s'])),[0,0,0]);
 const target=advanceKeyboardTarget([10,20,30],new Set(['w','ArrowUp']),20,.05);assert.ok(Math.abs(Math.hypot(target[0]-10,target[2]-30)-1)<1e-10);
 assert.deepEqual(advanceKeyboardTarget([0,0,0],new Set(['w']),10,.05),[.5,0,0]);assert.deepEqual(advanceKeyboardTarget([0,0,0],new Set(['w']),40,.05),[2,0,0]);
});
test('drag/keyboard follower keeps only newest target while a previous request is pending',async()=>{
 const sent=[];let finish;let first=true;const follower=createCartesianFollower({intervalMs:1,send:async xyz=>{sent.push(xyz);if(first){first=false;await new Promise(r=>finish=r);}}});
 follower.submit([1,0,0]);await delay(10);for(let i=2;i<=50;i++)follower.submit([i,0,0]);assert.equal(sent.length,1);
 finish();await delay(15);assert.deepEqual(sent,[[1,0,0],[50,0,0]]);follower.cancel();
});
test('cancel drops pending targets and stale callbacks cannot restart movement',async()=>{
 const sent=[];const follower=createCartesianFollower({intervalMs:100,send:async xyz=>sent.push(xyz)});
 follower.submit([1,0,0]);follower.cancel();await delay(10);assert.deepEqual(sent,[]);
});

test('keyboard release and blur send Stop, and held-key repeats cannot restart after Stop',async t=>{
 const {setupKeyboardCartesianControls}=await import('../keyboardCartesianControls.js');
 const old={window:globalThis.window,document:globalThis.document,Element:globalThis.Element};
 const win=new EventTarget(),doc=new EventTarget();const values={hardwareMode:{value:'keyboard'},hardwareSpeed:{value:'20'},hardwareX:{},hardwareY:{},hardwareZ:{}};
 doc.getElementById=id=>values[id];doc.hidden=false;globalThis.window=win;globalThis.document=doc;globalThis.Element=class{};
 const calls=[];const controls=setupKeyboardCartesianControls({domElement:{focus(){}},getState:()=>({connected:true,online:true,xyz_mm:[0,0,0]}),sendRequest:async(op,args)=>{calls.push({op,args});return{};},subscribe:()=>()=>{},showMessage(){}});
 t.after(()=>{controls.dispose();globalThis.window=old.window;globalThis.document=old.document;globalThis.Element=old.Element;});
 const key=(type,name,repeat=false)=>{const e=new Event(type,{cancelable:true});Object.defineProperties(e,{key:{value:name},repeat:{value:repeat}});win.dispatchEvent(e);};
 key('keydown','w');controls.update(0);controls.update(50);await delay(10);assert.equal(calls[0].op,'run_xyz');assert.deepEqual(calls[0].args.target_xyz_mm,[1,0,0]);assert.equal(calls[0].args.speed_mm_s,20);
 key('keyup','w');await delay(10);assert.equal(calls.at(-1).op,'stop');const n=calls.length;
 key('keydown','w',true);controls.update(100);await delay(10);assert.equal(calls.length,n);
 key('keydown','w');controls.update(150);controls.update(200);await delay(110);win.dispatchEvent(new Event('blur'));await delay(10);assert.equal(calls.at(-1).op,'stop');const stopped=calls.length;
 controls.update(300);await delay(110);assert.equal(calls.length,stopped);
});

test('an alarm clears held keys and queued keyboard targets; clearing it never resumes the old keypress',async t=>{
 const {setupKeyboardCartesianControls}=await import('../keyboardCartesianControls.js');
 const old={window:globalThis.window,document:globalThis.document,Element:globalThis.Element};
 const win=new EventTarget(),doc=new EventTarget();const values={hardwareMode:{value:'keyboard'},hardwareSpeed:{value:'20'},hardwareX:{},hardwareY:{},hardwareZ:{}};
 doc.getElementById=id=>values[id];globalThis.window=win;globalThis.document=doc;globalThis.Element=class{};
 let state={connected:true,online:true,xyz_mm:[0,0,0],deviceFaults:[]},listener;const calls=[];
 const controls=setupKeyboardCartesianControls({domElement:{focus(){}},getState:()=>state,sendRequest:async(op,args)=>{calls.push({op,args});return{};},subscribe:fn=>{listener=fn;return()=>{};},showMessage(){}});
 t.after(()=>{controls.dispose();Object.assign(globalThis,old);});
 const e=new Event('keydown',{cancelable:true});Object.defineProperty(e,'key',{value:'w'});win.dispatchEvent(e);
 controls.update(0);controls.update(50);await delay(10);assert.equal(calls.length,1);
 state={...state,deviceFaults:[{id:3,code:32,message:'3号负载过载'}]};listener(state);
 controls.update(100);await delay(110);assert.equal(calls.length,1);
 state={...state,deviceFaults:[]};listener(state);controls.update(150);await delay(110);assert.equal(calls.length,1);
});
