import { Object3D, Mesh, SphereGeometry, MeshBasicMaterial } from 'three';
import { TransformControls } from 'three/examples/jsm/controls/TransformControls.js';
import { hardwareState, subscribeHardware, setHardwareMessage } from './hardwarePanel.js';
import { motionBlockReason } from './hardwarePolicy.js';

export function setupEndEffectorControls({ robot, scene, camera, domElement, orbitControls,
  getState = hardwareState, subscribe = subscribeHardware, showMessage = setHardwareMessage,
  createTransform = (camera, element) => new TransformControls(camera, element) }) {
  const target = new Object3D(); target.name='end-effector-cartesian-target'; robot.add(target);
  const marker = new Mesh(new SphereGeometry(.005,16,12),new MeshBasicMaterial({color:0xffb54a,depthTest:false}));
  marker.renderOrder=20;target.add(marker);
  const transform = createTransform(camera,domElement);
  transform.setMode('translate');transform.setSpace('local');transform.setSize(.85);transform.attach(target);
  const helper = transform.getHelper();scene.add(helper);
  let activeDrag=false, hasTarget=false, connected=false;
  const mode=()=>document.getElementById('hardwareMode').value;
  const fields=['X','Y','Z'].map(axis=>document.getElementById(`hardware${axis}`));
  function updateVisibility() {
    const state=getState();
    const show=mode()==='drag'&&state.connected&&state.online&&!motionBlockReason(state);
    helper.visible=target.visible=show;transform.enabled=show;
  }
  function resetTarget(state=getState()) {
    if(state.xyz_mm){
      target.position.set(...state.xyz_mm.map(v=>v/1000));target.updateMatrixWorld(true);
      if(mode()==='drag')fields.forEach((field,i)=>{field.value=state.xyz_mm[i].toFixed(2);});
    }
  }
  function cancel() { activeDrag=false;hasTarget=false;transform.dragging=false;orbitControls.enabled=true;resetTarget();updateVisibility(); }
  const unsubscribe=subscribe(state=>{
    if((!state.connected&&connected)||motionBlockReason(state))cancel();connected=state.connected;
    if(!activeDrag&&!hasTarget)resetTarget(state);updateVisibility();
  });
  transform.addEventListener('dragging-changed',event=>{orbitControls.enabled=!event.value;});
  transform.addEventListener('mouseDown',()=>{
    const state=getState();
    if(!state.connected||!state.online||motionBlockReason(state)||mode()!=='drag')return;
    activeDrag=true;hasTarget=true;showMessage('正在调整目标点；点击运行后实物才移动。');
  });
  function updateDraft() {
    if(motionBlockReason(getState())){cancel();return;}
    const xyz=target.position.toArray().map(v=>v*1000);
    fields.forEach((field,i)=>field.value=xyz[i].toFixed(2));
    showMessage('目标点已调整，点击运行执行。');
  }
  // Editing the draft has no transport access; only the panel's Run sends run_xyz.
  transform.addEventListener('objectChange',()=>{if(activeDrag)updateDraft();});
  transform.addEventListener('mouseUp',()=>{if(activeDrag){updateDraft();activeDrag=false;}});
  window.addEventListener('hardware-stop',cancel);
  window.addEventListener('hardware-mode-change',cancel);
  updateVisibility();
  return { dispose(){unsubscribe();transform.detach();transform.dispose();scene.remove(helper);robot.remove(target);marker.geometry.dispose();marker.material.dispose();window.removeEventListener('hardware-stop',cancel);window.removeEventListener('hardware-mode-change',cancel);} };
}
