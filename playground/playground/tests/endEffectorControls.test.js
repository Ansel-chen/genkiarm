import test from 'node:test';
import assert from 'node:assert/strict';
import { Object3D, EventDispatcher, PerspectiveCamera } from 'three';
import { setupEndEffectorControls } from '../endEffectorControls.js';

test('drag edits a persistent XYZ preview without sending motion; Stop resets draft to measured position',t=>{
  const old={window:globalThis.window,document:globalThis.document};
  const fields={hardwareMode:{value:'drag'},hardwareX:{},hardwareY:{},hardwareZ:{}};
  globalThis.window=new EventTarget();globalThis.document={getElementById:id=>fields[id]};
  let state={connected:true,online:true,xyz_mm:[10,20,300],deviceFaults:[]};let publish;
  class DraftTransform extends EventDispatcher {
    setMode(){}setSpace(){}setSize(){}attach(target){this.object=target;}getHelper(){return new Object3D();}detach(){}dispose(){}
  }
  const transform=new DraftTransform(),robot=new Object3D(),orbit={enabled:true},messages=[];
  const controls=setupEndEffectorControls({robot,scene:new Object3D(),camera:new PerspectiveCamera(),domElement:{},orbitControls:orbit,
    getState:()=>state,subscribe:listener=>{publish=listener;listener(state);return()=>{};},showMessage:message=>messages.push(message),createTransform:()=>transform});
  t.after(()=>{controls.dispose();Object.assign(globalThis,old);});
  assert.deepEqual(transform.object.position.toArray(),[.01,.02,.3]);
  transform.dispatchEvent({type:'mouseDown'});transform.object.position.set(.1,.05,.35);
  transform.dispatchEvent({type:'objectChange'});transform.dispatchEvent({type:'mouseUp'});
  assert.deepEqual(['X','Y','Z'].map(axis=>Number(fields[`hardware${axis}`].value)),[100,50,350]);
  assert.deepEqual(state.xyz_mm,[10,20,300]);assert.match(messages.at(-1),/点击运行/);
  state={...state,xyz_mm:[11,20,300]};publish(state);assert.deepEqual(transform.object.position.toArray(),[.1,.05,.35]);
  window.dispatchEvent(new Event('hardware-stop'));assert.deepEqual(transform.object.position.toArray(),[.011,.02,.3]);
  assert.deepEqual(['X','Y','Z'].map(axis=>Number(fields[`hardware${axis}`].value)),[11,20,300]);assert.equal(orbit.enabled,true);
});
