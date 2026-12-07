import { SERVO_JOINTS } from './servoAngleControls.js';
import { JOINT_LIMITS, STANDBY_ANGLES, DRAG_SPEED_PRESETS, GAMEPAD_MIN_SPEED, GAMEPAD_MAX_SPEED, GAMEPAD_DEFAULT_SPEED, alarmMessage, motionBlockReason } from './hardwarePolicy.js';
import { setupDualArmPanel } from './dualArmPanel.js';
import { setupActInferencePanel } from './actInferencePanel.js';
let state = { connected: false, samples: [], running: false, available: true };
let socket; let sequence = 0; let initialized = false; let lastAt = 0; let seeded = false; let xyzSeeded = false;
let lastStateAt = 0;
let operationError = ''; const requests = new Map(); const listeners = new Set(); const originalIgnoreLimits = new Map();
let pidSeeded = false, pidMessage = '';
export function hardwareConnected() { return state.connected; }
export function hardwareState() { return { ...state, online: socket?.readyState === WebSocket.OPEN }; }
export function subscribeHardware(listener) { listeners.add(listener); listener(hardwareState()); return () => listeners.delete(listener); }
export function setHardwareMessage(message) { operationError = message; }
export function requestHardware(op, args = {}) {
  if (socket?.readyState !== WebSocket.OPEN) return Promise.reject(new Error('本地服务未连接'));
  const id = ++sequence;
  return new Promise((resolve, reject) => {
    const timer = setTimeout(() => { requests.delete(id); reject(new Error('操作回包超时；停止按钮仍可使用')); }, 10000);
    requests.set(id, { op, resolve, reject, timer }); socket.send(JSON.stringify({ id, op, args }));
  });
}
export function setupHardwarePanel() {
  if (initialized) return; initialized = true;
  const el = id => document.getElementById(id); const status = el('hardwareStatus');
  const dualArm = setupDualArmPanel(requestHardware, () => window.dispatchEvent(new Event('hardware-stop')));
  const actInference = setupActInferencePanel(requestHardware, () => window.dispatchEvent(new Event('hardware-stop')));
  const limitSummary = JOINT_LIMITS.map(([min,max],i) => `${i+1}号 ${min}°～${max}°`).join(' · ');
  el('hardwareJointLimitSummary').textContent = `目标软件限位：${limitSummary}。`;
  el('hardwareReadings').innerHTML = SERVO_JOINTS.map((joint,i) => `<tr><td>${joint.label}</td><td id="hw-angle-${i+1}">—</td><td><input id="hw-target-${i+1}" type="number" step="any" min="${JOINT_LIMITS[i][0]}" max="${JOINT_LIMITS[i][1]}" aria-label="${joint.label}目标角度" placeholder="连接后填入"></td></tr>`).join('');
  const fields = SERVO_JOINTS.map((_,i) => el(`hw-target-${i+1}`));
  const xyzFields = ['X','Y','Z'].map(axis => el(`hardware${axis}`));
  const pidFields = Object.fromEntries(['P','I','D'].map(key => [key,el(`hardwarePid${key}`)]));
  const mode = () => el('hardwareMode').value;
  function heartbeat() {
    if (socket?.readyState === WebSocket.OPEN) {
      socket.send(JSON.stringify({op:'heartbeat', observeLeader:mode()==='teleop'}));
    }
  }
  function modeChanged() {
    window.dispatchEvent(new Event('hardware-mode-change'));
    heartbeat();
  }
  let dragSpeed=200, gamepadSpeed=GAMEPAD_DEFAULT_SPEED, previousSpeedMode=null;
  function syncSpeedRange() {
    const slider=el('hardwareSpeed');const max=mode()==='drag'?300:mode()==='gamepad'?GAMEPAD_MAX_SPEED:60;
    slider.min=String(mode()==='gamepad'?GAMEPAD_MIN_SPEED:1);
    slider.max=String(max);
    if(mode()==='drag') {
      if(previousSpeedMode!=='drag'||!DRAG_SPEED_PRESETS.includes(Number(slider.value)))slider.value=String(dragSpeed);
    } else if(mode()==='gamepad'&&previousSpeedMode!=='gamepad')slider.value=String(gamepadSpeed);
    else if(Number(slider.value)>max)slider.value=String(max);
    previousSpeedMode=mode();
  }
  function fillCurrentXyz() { if (state.xyz_mm) xyzFields.forEach((field,i) => { field.value = state.xyz_mm[i].toFixed(2); }); }
  function modelFeedback() {
    const robot = window.robot;
    if (!robot || !state.connected || !state.updatedAt || Date.now()-state.updatedAt>1000) return;
    for (const sample of state.samples) {
      const joint = robot.joints[SERVO_JOINTS[sample.id-1].name];
      if (!originalIgnoreLimits.has(joint)) originalIgnoreLimits.set(joint,joint.ignoreLimits);
      joint.ignoreLimits = true; joint.setJointValue(sample.angle*Math.PI/180);
    }
    robot.updateMatrixWorld(true);
  }
  function render() {
    syncSpeedRange();
    const online = socket?.readyState === WebSocket.OPEN; const connected = state.connected && online;
    const blocked = motionBlockReason(state);
    const pending = [...requests.values()].some(x => ['run','run_xyz','run_gamepad','standby','pid_set','pid_restore'].includes(x.op));
    const pidBusy = [...requests.values()].some(x => x.op.startsWith('pid_'));
    const teleoperating = !!state.teleop;
    const actRunning = !!state.actRun;
    const teleopMode = mode() === 'teleop';
    const connecting = [...requests.values()].some(x => ['connect','disconnect'].includes(x.op));
    const readyForTrial = connected && seeded && !blocked && !state.stopWarning && !state.running &&
      !state.planning && !teleoperating && !pidBusy && !pending && !connecting && !actRunning;
    dualArm?.update(state, online, readyForTrial && state.owned && !teleoperating,
      false, teleopMode);
    actInference.update(hardwareState());
    el('connectRealRobot').textContent = state.connected ? '断开连接' : '连接机械臂';
    el('connectRealRobot').disabled = !online || !state.available || connecting || teleoperating || actRunning;
    el('hardwareRun').disabled = actRunning || !connected || !seeded || pending || !!blocked;
    el('hardwareStop').disabled = !connected;
    el('hardwareMode').disabled = teleoperating || actRunning;
    el('hardwareStandby').disabled = teleoperating || actRunning || !connected || !seeded || !!blocked || pidBusy || [...requests.values()].some(x => x.op==='standby');
    el('hardwareStandby').title = blocked || '返回固定关节角度：0°、90°、−90°、−90°、0°、0°';
    el('hardwareRun').hidden = ['keyboard','gamepad','teleop'].includes(mode());
    el('hardwareJointMode').hidden = mode() !== 'angles';
    el('hardwareCartesianMode').hidden = mode() === 'angles' || teleopMode;
    el('hardwareSpeedControl').hidden = teleopMode;
    el('hardwareActualXyz').hidden = teleopMode;
    el('hardwareJointLimitSummary').hidden = teleopMode;
    el('hardwareDragHint').hidden = mode() !== 'drag';
    el('hardwareKeyboardHint').hidden = mode() !== 'keyboard';
    el('hardwareGamepadHint').hidden = mode() !== 'gamepad';
    el('hardwareSpeed').hidden = mode() === 'drag';
    el('hardwareDragSpeeds').hidden = mode() !== 'drag';
    for(const speed of DRAG_SPEED_PRESETS)el(`hardwareDragSpeed${speed}`).setAttribute('aria-pressed',String(speed===Number(el('hardwareSpeed').value)));
    el('hardwareSpeedValue').textContent = el('hardwareSpeed').value;
    el('hardwareSpeedUnit').textContent = mode() === 'angles' ? '°/s' : 'mm/s';
    xyzFields.forEach(f => { f.disabled = !connected; f.readOnly = ['drag','keyboard','gamepad'].includes(mode()); });
    el('hardwareUseCurrent').disabled = !connected || !state.xyz_mm;
    el('hardwareUseCurrent').hidden = mode() !== 'xyz';
    fields.forEach(f => { f.disabled = !connected; });
    for (let id=1;id<=6;id++) {
      const sample = state.connected ? state.samples.find(s=>s.id===id) : null;
      const output = el(`hw-angle-${id}`);
      output.textContent = sample ? `${sample.angle.toFixed(2)}°${sample.status ? ` · ${alarmMessage(sample.status)}` : ''}` : '—';
      output.title = sample ? `${sample.voltage} V · ${sample.temperature} ℃` : '';
    }
    el('hardwareActualXyz').textContent = state.xyz_mm ? state.xyz_mm.map((v,i)=>`${['X','Y','Z'][i]} ${v.toFixed(2)}`).join(' · ')+' mm' : (state.kinematicsError || '等待末端位置反馈');
    const stale = state.updatedAt && Date.now()-state.updatedAt > 1000;
    const hz = stale ? `反馈已过期 ${((Date.now()-state.updatedAt)/1000).toFixed(1)} 秒` : Number.isFinite(state.sampleHz) ? `${state.sampleHz.toFixed(1)} Hz` : '正在读取';
    const activity = state.stopWarning ? '停止未确认' : state.deviceFaults?.length ? '舵机报警' : state.planning ? '求解中' : state.running ? '运行中' : '已连接';
    el('hardwareFreshness').textContent = state.connected ? `${hz} · ${activity}${state.readErrorCount?` · 通信读取异常 ${state.readErrorCount} 次`:''}` : '连接后填入当前位置。';
    el('hardwareFreshness').title = state.lastReadFault?.error || '';
    const pidRows=connected?(state.pid?.rows||[]):[];
    if(!pidSeeded&&pidRows.length===6){
      for(const key of ['P','I','D']){
        const complete=pidRows.every(row=>Number.isInteger(row[key]));
        const same=complete&&pidRows.every(row=>row[key]===pidRows[0][key]);
        pidFields[key].value=same?pidRows[0][key]:'';pidFields[key].placeholder=complete?'各机不同':'读取不完整';
      }
      pidSeeded=true;
    }
    el('hardwarePidRead').disabled=!connected||pidBusy||teleoperating||actRunning;
    el('hardwarePidApply').disabled=teleoperating||actRunning||!connected||pidBusy||state.running||state.planning||!!blocked;
    el('hardwarePidRestore').disabled=teleoperating||actRunning||!connected||pidBusy||state.running||state.planning||state.pid?.baseline?.length!==6;
    el('hardwarePidApply').title=state.running||state.planning?'请先点击停止，再应用PID':blocked||'统一修改六个舵机并逐个读回';
    el('hardwarePidReadings').innerHTML=SERVO_JOINTS.map((joint,i)=>{
      const row=pidRows.find(row=>row.id===i+1);
      return `<tr><td>${joint.label}</td>${['P','I','D'].map(key=>`<td>${Number.isInteger(row?.[key])?row[key]:'—'}</td>`).join('')}</tr>`;
    }).join('');
    const pidFaults=pidRows.filter(row=>row.error||row.alarm).map(row=>row.error||`${row.id}号${alarmMessage(row.alarm)}`);
    el('hardwarePidStatus').textContent=pidMessage||state.pid?.errors?.join('；')||pidFaults.join('；')||(connected?'表中为实际读回值；输入框是待应用到全部舵机的统一目标。':'连接后读取各舵机当前PID。');
    status.textContent = (state.deviceFaults?.length || state.stopWarning ? state.error || blocked : '') || blocked || operationError || state.error || (state.planning ? '正在求解目标，停止可随时取消。' : state.connected ? '选择移动方式，运行会驱动实物；停止保持当前位置。' : '连接只读取位置；点击运行、返回待机或按移动键才驱动实物。');
  }
  async function command(op,args={}) {
    const isPid=op.startsWith('pid_');
    if(isPid)pidMessage='';else operationError = '';
    const pending = requestHardware(op,args); render();
    try {
      const result = await pending;
      if (op==='stop') operationError=result?.deviceFaults?.length ? '停止目标已发送，舵机报警仍存在；请支撑并断电检查。' : '已停止，保持当前位置。';
      if (op==='standby') operationError='待机目标已发送；停止可随时中止。';
      if(isPid){
        if(result?.pid)state={...state,pid:result.pid,pidUpdatedAt:result.pidUpdatedAt};
        if(op==='pid_restore')pidSeeded=false;
        pidMessage=op==='pid_set'?'已应用到六个舵机，并逐个读回确认。':op==='pid_restore'?'已恢复各舵机本次连接时的PID。':'已读取六个舵机的当前PID。';
      }
      return result;
    }
    catch (error) {
      if (!error.cancelled) {if(isPid)pidMessage=error.message;else operationError=error.message;}
    }
    finally { render(); }
  }
  function open() {
    socket = new WebSocket(`${location.protocol==='https:'?'wss:':'ws:'}//${location.host}/hardware-ws`);
    socket.addEventListener('open',()=>{ heartbeat(); render(); });
    socket.addEventListener('message',event=>{
      const message=JSON.parse(event.data);
      if (message.type==='state') {
        lastStateAt=Date.now();
        const wasConnected=state.connected;
        const newFault=message.deviceFaults?.length && (!state.deviceFaults?.length || message.faultGeneration!==state.faultGeneration);
        state=message; document.body.classList.toggle('hardware-live',state.connected);
        if(newFault){operationError='';window.dispatchEvent(new Event('hardware-stop'));}
        if (!state.connected) { seeded=false;xyzSeeded=false;pidSeeded=false;pidMessage='';if(wasConnected){for(const[joint,value]of originalIgnoreLimits)joint.ignoreLimits=value;originalIgnoreLimits.clear();} }
        if (state.connected&&!seeded&&state.samples.length===6) { for(const sample of state.samples)fields[sample.id-1].value=(sample.id===6?Math.max(JOINT_LIMITS[5][0],sample.angle):sample.angle).toFixed(2);seeded=true; }
        if (state.xyz_mm&&!xyzSeeded) { fillCurrentXyz();xyzSeeded=true; }
        if (state.updatedAt!==lastAt) { modelFeedback();lastAt=state.updatedAt; }
        for(const listener of listeners)listener(hardwareState());render();
      } else if (message.type==='act-run') {
        actInference.receive(message);
        render();
      } else if (message.type==='camera-preview' || message.type==='teleop-status') {
        dualArm?.receive(message);
        render();
      } else if (message.type==='result') {
        const request=requests.get(message.id);if(!request)return;requests.delete(message.id);clearTimeout(request.timer);
        if(message.ok) request.resolve(message.data);
        else {const error=new Error(message.error);error.cancelled=message.cancelled;request.reject(error);}
        render();
      }
    });
    socket.addEventListener('close',()=>{
      dualArm?.disconnected();
      actInference.disconnected();
      state = { connected:false, samples:[], running:false, available:true };
      lastAt=lastStateAt=0;
      seeded=xyzSeeded=pidSeeded=false;
      pidMessage='';
      document.body.classList.toggle('hardware-live',false);
      for (const [joint,value] of originalIgnoreLimits) joint.ignoreLimits=value;
      originalIgnoreLimits.clear();
      for(const request of requests.values()){clearTimeout(request.timer);request.reject(new Error('本地服务已断开'));}requests.clear();
      window.dispatchEvent(new Event('hardware-stop'));
      for(const listener of listeners)listener(hardwareState());
      operationError='本地连接断开；通信失效时可断开外接电源停止。';render();setTimeout(open,1500);
    });
  }
  el('connectRealRobot').addEventListener('click',()=>void command(state.connected?'disconnect':'connect'));
  el('hardwareRun').addEventListener('click',()=>{
    if (['keyboard','gamepad','teleop'].includes(mode())) return;
    const inputs = mode()==='angles'?fields:xyzFields;
    if(inputs.some(f=>f.value===''||!Number.isFinite(f.valueAsNumber)||!f.checkValidity())){operationError=mode()==='angles'?`目标角度范围：${limitSummary}。`:'请填写有效目标数值。';render();return;}
    if(mode()==='angles')void command('run',{angles:fields.map(f=>f.valueAsNumber),speed_deg_s:Number(el('hardwareSpeed').value)});
    else void command('run_xyz',{target_xyz_mm:xyzFields.map(f=>f.valueAsNumber),speed_mm_s:Number(el('hardwareSpeed').value),...(mode()==='drag'?{joint_speed_cap_deg_s:180}:{})});
  });
  function stopHardware() {
    window.dispatchEvent(new Event('hardware-stop'));
    void command(state.actRun ? 'act_stop' : 'stop');
  }
  el('hardwareStop').addEventListener('click',stopHardware);
  el('hardwareStandby').addEventListener('click',()=>{
    window.dispatchEvent(new Event('hardware-stop'));
    el('hardwareMode').value='angles';modeChanged();
    syncSpeedRange();
    fields.forEach((field,i)=>{field.value=STANDBY_ANGLES[i];});
    void command('standby',{speed_deg_s:Number(el('hardwareSpeed').value)});
  });
  el('hardwareUseCurrent').addEventListener('click',fillCurrentXyz);
  el('hardwareMode').addEventListener('change',()=>{
    const moving = state.running || state.planning || [...requests.values()].some(x => ['run','run_xyz','run_gamepad','standby'].includes(x.op));
    modeChanged();xyzSeeded=false;fillCurrentXyz();if(state.xyz_mm)xyzSeeded=true;operationError='';
    if(moving)void command('stop');render();
  });
  el('hardwareSpeed').addEventListener('input',()=>{
    if(mode()==='gamepad')gamepadSpeed=Number(el('hardwareSpeed').value);
    render();
  });
  el('hardwarePidRead').addEventListener('click',()=>void command('pid_read'));
  el('hardwarePidApply').addEventListener('click',()=>{
    const values=Object.fromEntries(['P','I','D'].map(key=>[key,pidFields[key].valueAsNumber]));
    if(Object.entries(values).some(([key,value])=>pidFields[key].value===''||!Number.isInteger(value)||value<0||value>254)){
      pidMessage='P、I、D必须填写0～254的整数。';render();return;
    }
    window.dispatchEvent(new Event('hardware-stop'));void command('pid_set',values);
  });
  el('hardwarePidRestore').addEventListener('click',()=>{window.dispatchEvent(new Event('hardware-stop'));void command('pid_restore');});
  for(const speed of DRAG_SPEED_PRESETS)el(`hardwareDragSpeed${speed}`).addEventListener('click',()=>{
    dragSpeed=speed;el('hardwareSpeed').value=String(speed);render();
  });
  setInterval(()=>{
    render();
    if (state.connected && lastStateAt && Date.now()-lastStateAt>2000 && socket?.readyState===WebSocket.OPEN) {
      socket.close();
      return;
    }
    heartbeat();
  },500);
  open();
}
