import { hardwareState, subscribeHardware, requestHardware, setHardwareMessage } from './hardwarePanel.js';
import { createCartesianFollower } from './cartesianFollower.js';
import { motionBlockReason } from './hardwarePolicy.js';

const vectors = { w:[1,0,0], s:[-1,0,0], a:[0,1,0], d:[0,-1,0], ArrowUp:[0,0,1], ArrowDown:[0,0,-1] };
export function keyboardDirection(keys) {
  const direction=[0,0,0];
  for(const key of keys) if(vectors[key]) vectors[key].forEach((v,i)=>direction[i]+=v);
  const length=Math.hypot(...direction);
  return length ? direction.map(v=>v/length) : direction;
}
export function advanceKeyboardTarget(target, keys, speed, seconds) {
  if(!Number.isFinite(speed)||speed<=0||!Number.isFinite(seconds)||seconds<0)throw new Error('键盘速度或时间无效');
  const vector=keyboardDirection(keys);
  return target.map((v,i)=>v+vector[i]*speed*Math.min(seconds,.05));
}
export function setupKeyboardCartesianControls({ domElement, getState = hardwareState, sendRequest = requestHardware, subscribe = subscribeHardware, showMessage = setHardwareMessage }) {
  const keys=new Set();let desired=null,lastTime=null;
  const mode=()=>document.getElementById('hardwareMode').value;
  const xyzFields=['X','Y','Z'].map(axis=>document.getElementById(`hardware${axis}`));
  const follower=createCartesianFollower({
    send:xyz=>sendRequest('run_xyz',{target_xyz_mm:xyz,continuous:true,speed_mm_s:Number(document.getElementById('hardwareSpeed').value)}),
    onError:error=>{cancel(true);showMessage(error.message);},
  });
  function cancel(sendStop=false) {
    const active=keys.size>0||desired!==null;
    keys.clear();desired=null;lastTime=null;follower.cancel();
    if(sendStop&&active&&getState().connected&&getState().online)void sendRequest('stop').catch(error=>showMessage(error.message));
  }
  function down(event) {
    const key=event.key.length===1?event.key.toLowerCase():event.key;
    if(mode()!=='keyboard'||!vectors[key]||event.repeat||event.ctrlKey||event.metaKey||event.altKey)return;
    if(event.target instanceof Element&&event.target.closest('input,textarea,select,[contenteditable]'))return;
    const state=getState();if(!state.connected||!state.online||state.teaching||!state.xyz_mm||motionBlockReason(state))return;
    event.preventDefault();if(!keys.size)desired=[...state.xyz_mm];keys.add(key);
    showMessage('键盘移动中：松开按键或点击停止即可中止。');
  }
  function up(event) {
    const key=event.key.length===1?event.key.toLowerCase():event.key;
    if(!keys.has(key))return;event.preventDefault();keys.delete(key);if(!keys.size)cancel(true);
  }
  function blur(){cancel(true);}
  function visibility(){if(document.hidden)cancel(true);}
  function focus(event){if(event.target instanceof Element&&event.target.closest('input,textarea,select,[contenteditable]'))cancel(true);}
  function modeChanged(){cancel(false);if(mode()==='keyboard')domElement.focus({preventScroll:true});}
  function stopped(){cancel(false);}
  window.addEventListener('keydown',down);window.addEventListener('keyup',up);window.addEventListener('blur',blur);
  document.addEventListener('visibilitychange',visibility);document.addEventListener('focusin',focus);
  window.addEventListener('hardware-mode-change',modeChanged);window.addEventListener('hardware-stop',stopped);
  const unsubscribe=subscribe(state=>{if(!state.connected||!state.online||state.teaching||motionBlockReason(state))cancel(false);});
  return {
    update(time){
      const seconds=lastTime===null?0:(time-lastTime)/1000;lastTime=time;
      if(mode()!=='keyboard'||!keys.size)return;
      if(motionBlockReason(getState())){cancel(false);return;}
      if(!desired){if(getState().xyz_mm)desired=[...getState().xyz_mm];else return;}
      desired=advanceKeyboardTarget(desired,keys,Number(document.getElementById('hardwareSpeed').value),seconds);
      xyzFields.forEach((field,i)=>field.value=desired[i].toFixed(2));follower.submit(desired);
    },
    dispose(){cancel(false);unsubscribe();window.removeEventListener('keydown',down);window.removeEventListener('keyup',up);window.removeEventListener('blur',blur);document.removeEventListener('visibilitychange',visibility);document.removeEventListener('focusin',focus);window.removeEventListener('hardware-mode-change',modeChanged);window.removeEventListener('hardware-stop',stopped);},
  };
}
