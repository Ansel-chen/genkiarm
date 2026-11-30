import { SERVO_JOINTS } from './servoAngleControls.js';
import { JOINT_LIMITS, STANDBY_ANGLES, alarmMessage, motionBlockReason } from './hardwarePolicy.js';
let state = { connected: false, samples: [], running: false, available: true };
let socket; let sequence = 0; let initialized = false; let lastAt = 0; let seeded = false; let xyzSeeded = false;
let operationError = ''; const requests = new Map(); const listeners = new Set(); const originalIgnoreLimits = new Map();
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
  el('hardwareReadings').innerHTML = SERVO_JOINTS.map((joint,i) => `<tr><td>${joint.label}</td><td id="hw-angle-${i+1}">—</td><td><input id="hw-target-${i+1}" type="number" step="any" min="${JOINT_LIMITS[i][0]}" max="${JOINT_LIMITS[i][1]}" aria-label="${joint.label}目标角度" placeholder="连接后填入"></td></tr>`).join('');
  const fields = SERVO_JOINTS.map((_,i) => el(`hw-target-${i+1}`));
  const xyzFields = ['X','Y','Z'].map(axis => el(`hardware${axis}`));
  const teachSupport = el('hardwareTeachSupported');
  const teachPreviews = {front:el('hardwareTeachPreview'), wrist:el('hardwareTeachWristPreview')};
  const displayedFrames = {front:null, wrist:null};
  let teachingError = '';
  const mode = () => el('hardwareMode').value;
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
    const online = socket?.readyState === WebSocket.OPEN; const connected = state.connected && online;
    const blocked = motionBlockReason(state);
    const pending = [...requests.values()].some(x => ['run','run_xyz','standby'].includes(x.op));
    const teachBusy = [...requests.values()].some(x => x.op.startsWith('teach_'));
    const teaching = !!state.teaching;
    const replay = state.teachReplay;
    const replayActive = !!replay?.active;
    const connecting = [...requests.values()].some(x => ['connect','disconnect'].includes(x.op));
    el('connectRealRobot').textContent = state.connected ? '断开连接' : '连接机械臂';
    el('connectRealRobot').disabled = !online || !state.available || connecting;
    el('hardwareRun').disabled = teaching || teachBusy || replayActive || !connected || !seeded || pending || !!blocked;
    el('hardwareStop').disabled = !connected;
    el('hardwareMode').disabled = teaching || teachBusy || replayActive;
    el('hardwareStandby').disabled = teaching || teachBusy || replayActive || !connected || !seeded || !!blocked || [...requests.values()].some(x => x.op==='standby');
    el('hardwareStandby').title = blocked || '返回固定关节角度：0°、90°、−90°、−90°、0°、0°';
    el('hardwareRun').hidden = mode() === 'keyboard';
    el('hardwareJointMode').hidden = mode() !== 'angles';
    el('hardwareCartesianMode').hidden = mode() === 'angles';
    el('hardwareDragHint').hidden = mode() !== 'drag';
    el('hardwareKeyboardHint').hidden = mode() !== 'keyboard';
    el('hardwareSpeedValue').textContent = el('hardwareSpeed').value;
    el('hardwareSpeedUnit').textContent = mode() === 'angles' ? '°/s' : 'mm/s';
    xyzFields.forEach(f => { f.disabled = !connected; f.readOnly = ['drag','keyboard'].includes(mode()); });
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
    const canTeach = connected && state.owned && !teachBusy && !pending && !replayActive && !state.running && !state.planning && !state.teachingRecording;
    const verifiedOff = teaching && state.samples.length === 6 && state.samples.every(s => s.torque === 0);
    teachSupport.disabled = !canTeach || verifiedOff;
    el('hardwareTeachRelease').disabled = !canTeach || !teachSupport.checked || verifiedOff;
    el('hardwareTeachStart').disabled = !canTeach || (!teachSupport.checked && !verifiedOff);
    el('hardwareTeachStart').textContent = verifiedOff ? '开始录制' : '释放扭矩并开始录制';
    el('hardwareTeachFinish').disabled = !connected || !state.owned || teachBusy || !state.teachingRecording;
    el('hardwareTeachRetry').disabled = el('hardwareTeachFinish').disabled;
    el('hardwareTeachExit').disabled = !connected || !state.owned || teachBusy || !teaching || state.teachingRecording;
    const replayButton = el('hardwareTeachReplay');
    replayButton.textContent = replayActive ? '停止回放' : '回放上次示教';
    replayButton.disabled = !connected || !state.owned ||
      (!replayActive && (!canTeach || !!blocked || !!state.stopWarning));
    const replayStatus = replay?.phase === 'approach' ? `正在回到起始姿态 · ${replay.name}` :
      replay?.phase === 'playing' ? `回放 ${replay.name} · ${replay.step} / ${replay.total} 帧` :
      replay?.phase === 'done' ? `已回放 ${replay.name}` :
      replay?.phase === 'stopped' ? (replay.error || '回放已停止') : '';
    const replayAdjustment = replay?.adjustedFrames
      ? ` · ${replay.adjustedFrames} 帧按限位修正，最大 ${replay.maxLimitAdjustmentDeg.toFixed(2)}°` : '';
    el('hardwareTeachReplayStatus').textContent = replayStatus + replayAdjustment;
    el('hardwareTeachReplaySource').textContent = connected && state.latestTeachingName ? `最近保存 ${state.latestTeachingName}` : '';
    const teachingResult = state.teachResult;
    el('hardwareTeachStatus').textContent = teachBusy ? '正在处理示教操作…' : teachingError ||
      (
      state.teachingRecording ? `六轴已释放扭矩，双相机录制中 · ${state.teachCount ?? 0} 个关节样本` :
      teachingResult?.discarded ? '本段已标记为废弃。摆好起始姿态后，点击「开始录制」。' :
      teachingResult ? (teachingResult.error ? `示教中断，已保留原始文件：${teachingResult.error}` : `已保存 ${teachingResult.name} · ${teachingResult.count} 个关节样本`) :
      verifiedOff ? '六轴已释放扭矩，可以手动移动。' :
      teaching ? '示教已锁定运动，请确认扭矩反馈。' :
      !connected ? '请先连接机械臂。' :
      state.running || state.planning ? '请先点「停止并保持」。' : '托住大臂后勾选确认，再释放扭矩。'
      );
    el('hardwareTeachTorque').textContent = connected && state.samples.length === 6
      ? state.samples.map(s => `${s.id}号 ${s.torque === 0 ? '已释放' : '有扭矩'}`).join(' · ')
      : '等待六轴扭矩反馈。';
    const teachingFrames = connected && state.owned && state.teachingRecording ? state.teachFrames : null;
    el('hardwareTeachPreviews').hidden = !teachingFrames;
    for (const [view, preview] of Object.entries(teachPreviews)) {
      const frame = teachingFrames?.[view] ?? null;
      if (frame === displayedFrames[view]) continue;
      displayedFrames[view] = frame;
      if (frame) preview.src = `/teaching-preview.jpg?view=${view}&frame=${encodeURIComponent(frame)}`;
      else preview.removeAttribute('src');
    }
    status.textContent = (state.deviceFaults?.length || state.stopWarning ? state.error || blocked : '') || blocked || operationError || state.error || (state.planning ? '正在求解目标，停止可随时取消。' : state.connected ? '选择移动方式，运行会驱动实物；停止保持当前位置。' : '连接只读取位置；点击运行、返回待机或按移动键才驱动实物。');
  }
  async function command(op,args={}) {
    const isTeaching = op.startsWith('teach_');
    if (isTeaching) teachingError = '';
    operationError = ''; const pending = requestHardware(op,args); render();
    try {
      const result = await pending;
      if (op==='stop') operationError=result?.deviceFaults?.length ? '停止目标已发送，舵机报警仍存在；请支撑并断电检查。' : '已停止，保持当前位置。';
      if (op==='standby') operationError='待机目标已发送；停止可随时中止。';
      return result;
    }
    catch (error) { if (isTeaching) teachingError=error.message; else if (!error.cancelled) operationError=error.message; }
    finally { render(); }
  }
  function open() {
    socket = new WebSocket(`${location.protocol==='https:'?'wss:':'ws:'}//${location.host}/hardware-ws`);
    socket.addEventListener('open',render);
    socket.addEventListener('message',event=>{
      const message=JSON.parse(event.data);
      if (message.type==='state') {
        const wasConnected=state.connected;
        const newFault=message.deviceFaults?.length && (!state.deviceFaults?.length || message.faultGeneration!==state.faultGeneration);
        state=message; document.body.classList.toggle('hardware-live',state.connected);
        if(newFault){operationError='';window.dispatchEvent(new Event('hardware-stop'));}
        if (!state.connected) { seeded=false;xyzSeeded=false;teachSupport.checked=false;if(wasConnected){for(const[joint,value]of originalIgnoreLimits)joint.ignoreLimits=value;originalIgnoreLimits.clear();} }
        if (state.connected&&!seeded&&state.samples.length===6) { for(const sample of state.samples)fields[sample.id-1].value=(sample.id===6?Math.max(JOINT_LIMITS[5][0],sample.angle):sample.angle).toFixed(2);seeded=true; }
        if (state.xyz_mm&&!xyzSeeded) { fillCurrentXyz();xyzSeeded=true; }
        if (state.updatedAt!==lastAt) { modelFeedback();lastAt=state.updatedAt; }
        for(const listener of listeners)listener(hardwareState());render();
      } else if (message.type==='result') {
        const request=requests.get(message.id);if(!request)return;requests.delete(message.id);clearTimeout(request.timer);
        if(message.ok) request.resolve(message.data);
        else {const error=new Error(message.error);error.cancelled=message.cancelled;request.reject(error);}
        render();
      }
    });
    socket.addEventListener('close',()=>{
      for(const request of requests.values()){clearTimeout(request.timer);request.reject(new Error('本地服务已断开'));}requests.clear();
      window.dispatchEvent(new Event('hardware-stop'));
      for(const listener of listeners)listener(hardwareState());
      operationError='本地连接断开；通信失效时可断开外接电源停止。';render();setTimeout(open,1500);
    });
  }
  el('connectRealRobot').addEventListener('click',()=>void command(state.connected?'disconnect':'connect'));
  teachSupport.addEventListener('change',render);
  function startTeach(op, button) {
    if (button.disabled) return;
    teachSupport.checked=false;
    window.dispatchEvent(new Event('hardware-stop'));
    el('hardwareMode').value='angles';
    window.dispatchEvent(new Event('hardware-mode-change'));
    void command(op);
  }
  el('hardwareTeachRelease').addEventListener('click',event=>startTeach('teach_release',event.currentTarget));
  el('hardwareTeachStart').addEventListener('click',event=>startTeach('teach_start',event.currentTarget));
  el('hardwareTeachFinish').addEventListener('click',()=>void command('teach_finish'));
  el('hardwareTeachRetry').addEventListener('click',event=>{
    if (!event.currentTarget.disabled) void command('teach_retry');
  });
  el('hardwareTeachExit').addEventListener('click',()=>void command('teach_exit'));
  el('hardwareTeachReplay').addEventListener('click',event=>{
    if (event.currentTarget.disabled) return;
    if (state.teachReplay?.active) stopHardware();
    else {
      window.dispatchEvent(new Event('hardware-stop'));
      void command('teach_replay');
    }
  });
  el('hardwareRun').addEventListener('click',()=>{
    const inputs = mode()==='angles'?fields:xyzFields;
    if(inputs.some(f=>f.value===''||!Number.isFinite(f.valueAsNumber)||!f.checkValidity())){operationError=mode()==='angles'?'请按各关节输入框的限位填写目标角度。':'请填写有效目标数值。';render();return;}
    if(mode()==='angles')void command('run',{angles:fields.map(f=>f.valueAsNumber),speed_deg_s:Number(el('hardwareSpeed').value)});
    else void command('run_xyz',{target_xyz_mm:xyzFields.map(f=>f.valueAsNumber),speed_mm_s:Number(el('hardwareSpeed').value)});
  });
  function stopHardware() {
    window.dispatchEvent(new Event('hardware-stop'));
    void command('stop');
  }
  el('hardwareStop').addEventListener('click',stopHardware);
  el('hardwareStandby').addEventListener('click',()=>{
    window.dispatchEvent(new Event('hardware-stop'));
    el('hardwareMode').value='angles';window.dispatchEvent(new Event('hardware-mode-change'));
    fields.forEach((field,i)=>{field.value=STANDBY_ANGLES[i];});
    void command('standby',{speed_deg_s:Number(el('hardwareSpeed').value)});
  });
  el('hardwareUseCurrent').addEventListener('click',fillCurrentXyz);
  el('hardwareMode').addEventListener('change',()=>{
    const moving = state.running || state.planning || [...requests.values()].some(x => ['run','run_xyz','standby'].includes(x.op));
    window.dispatchEvent(new Event('hardware-mode-change'));xyzSeeded=false;fillCurrentXyz();if(state.xyz_mm)xyzSeeded=true;operationError='';
    if(moving)void command('stop');render();
  });
  el('hardwareSpeed').addEventListener('input',render);
  setInterval(()=>{render();if(socket?.readyState===WebSocket.OPEN)socket.send(JSON.stringify({op:'heartbeat'}));},500);
  open();
}
