import { SERVO_JOINTS } from './servoAngleControls.js';
import { DEFAULT_DIRECTIONS } from './hardwareController.js';
let state = { connected: false, samples: [], maps: [], armed: null, available: true };
let socket; let sequence = 0; let pending = false; let initialized = false; let lastAt = 0;
let operationError = '';
const originalIgnoreLimits = new Map();
export function hardwareConnected() { return state.connected; }
export function setupHardwarePanel() {
  if (initialized) return; initialized = true;
  const el = id => document.getElementById(id);
  const status = el('hardwareStatus');
  const names = SERVO_JOINTS.map(x => x.label);
  el('hardwareJoint').innerHTML = names.map((name, i) => `<option value="${i + 1}">${name}</option>`).join('');
  el('hardwareReadings').innerHTML = names.map((name, i) => `<tr><td>${name}</td><td id="hw-angle-${i + 1}">—</td><td id="hw-raw-${i + 1}">—</td><td id="hw-voltage-${i + 1}">—</td><td id="hw-torque-${i + 1}">—</td></tr>`).join('');
  const selected = () => Number(el('hardwareJoint').value);
  function loadMap() {
    const map = state.maps[selected() - 1];
    el('hardwareDirection').value = map?.direction ?? DEFAULT_DIRECTIONS[selected() - 1];
    el('hardwareMin').value = map?.min ?? '';
    el('hardwareMax').value = map?.max ?? '';
    el('hardwareMin').min = selected() === 6 ? '0' : '-90';
    el('hardwareMax').max = '90';
    el('hardwareLimitsConfirmed').checked = map?.verified ?? false;
    el('hardwareSupported').checked = false;
    el('hardwareTarget').value = ''; render();
  }
  function applyFeedback() {
    const robot = window.robot;
    if (!robot || !state.connected || !state.updatedAt || Date.now() - state.updatedAt > 1000) return;
    for (const sample of state.samples) {
      const joint = robot.joints[SERVO_JOINTS[sample.id - 1].name];
      if (!originalIgnoreLimits.has(joint)) originalIgnoreLimits.set(joint, joint.ignoreLimits);
      // Measurements must not be silently clamped to the model's generic +/-90 limits.
      joint.ignoreLimits = true; joint.setJointValue(sample.angle * Math.PI / 180);
    }
    robot.updateMatrixWorld(true);
  }
  function restoreLimits() {
    for (const [joint, value] of originalIgnoreLimits) joint.ignoreLimits = value;
    originalIgnoreLimits.clear();
  }
  function render() {
    const fresh = state.updatedAt && Date.now() - state.updatedAt <= 1000 && socket?.readyState === WebSocket.OPEN;
    const usable = fresh && state.connected && state.owned && !pending && !state.error && !state.needsStop;
    const map = state.maps[selected() - 1];
    el('connectRealRobot').textContent = state.connected ? '断开实物连接' : '连接并读取实物';
    el('connectRealRobot').disabled = pending || !state.available || socket?.readyState !== WebSocket.OPEN;
    el('hardwareJoint').disabled = pending || state.armed !== null;
    el('hardwareSaveMap').disabled = !usable || state.armed !== null;
    el('hardwareArm').disabled = !usable || state.armed !== null || map?.direction == null;
    const armed = usable && state.armed === selected();
    for (const id of ['hardwareJogMinus', 'hardwareJogPlus']) el(id).disabled = !armed;
    el('hardwareMove').disabled = !armed || !map?.verified;
    el('hardwareStop').disabled = !state.connected || !state.owned || pending || state.armed === null;
    el('hardwareRelease').disabled = !state.connected || !state.owned || pending;
    const rate = Number.isFinite(state.sampleHz) ? `${state.sampleHz.toFixed(1)} Hz · ` : '';
    const readTime = Number.isFinite(state.readDurationMs) ? `读取 ${state.readDurationMs.toFixed(1)} ms · ` : '';
    const faults = state.readErrorCount > 0 ? `读取异常 ${state.readErrorCount} 次 · ` : '';
    el('hardwareFreshness').title = state.lastReadFault?.error || '';
    el('hardwareFreshness').textContent = state.updatedAt ? `${fresh ? '反馈更新中' : '反馈已过期'} · ${rate}${readTime}${faults}最近 ${Math.max(0, (Date.now() - state.updatedAt) / 1000).toFixed(1)} 秒前` : '尚无实物反馈';
    if (!state.connected) {
      for (let id = 1; id <= 6; id++) for (const field of ['angle', 'raw', 'voltage', 'torque']) el(`hw-${field}-${id}`).textContent = '—';
    }
    for (const sample of (state.connected ? state.samples : [])) {
      el(`hw-angle-${sample.id}`).textContent = `${sample.angle.toFixed(1)}°${sample.directionVerified ? '' : '*'}`;
      el(`hw-raw-${sample.id}`).textContent = sample.position;
      el(`hw-voltage-${sample.id}`).textContent = `${sample.voltage.toFixed(1)}V`;
      el(`hw-torque-${sample.id}`).textContent = sample.torque ? '开启' : '关闭';
    }
  }
  function command(op, args = {}) {
    if (pending || socket?.readyState !== WebSocket.OPEN) return;
    operationError = ''; pending = true; render(); status.textContent = '正在处理…';
    const id = ++sequence;
    socket.send(JSON.stringify({ id, op, args }));
    setTimeout(() => {
      if (pending && sequence === id) { pending = false; status.textContent = '操作响应超时，结果不确定；请检查实物，暂勿继续控制。'; render(); }
    }, 6000);
  }
  function open() {
    socket = new WebSocket(`${location.protocol === 'https:' ? 'wss:' : 'ws:'}//${location.host}/hardware-ws`);
    socket.addEventListener('open', render);
    socket.addEventListener('message', event => {
      const message = JSON.parse(event.data);
      if (message.type === 'state') {
        const wasConnected = state.connected; const oldMaps = JSON.stringify(state.maps);
        state = message;
        document.body.classList.toggle('hardware-live', state.connected);
        if (!state.connected && wasConnected) restoreLimits();
        if (oldMaps !== JSON.stringify(state.maps)) loadMap();
        if (state.updatedAt !== lastAt) { applyFeedback(); lastAt = state.updatedAt; }
        status.textContent = operationError || state.error || (state.connected ? (state.needsStop ? '控制已锁定，请支撑后关闭扭矩并检查实物。' : state.armed ? `${state.armed}号控制已启用，模型显示实际反馈。` : '已连接 · 持续读取实物。扭矩状态见下表。') : '未连接。连接只读取位置，不开启扭矩。');
        render();
      } else if (message.type === 'result' && message.id === sequence) {
        pending = false; operationError = message.ok ? '' : message.error; status.textContent = message.ok ? '操作完成。' : message.error; render();
      }
    });
    socket.addEventListener('close', () => {
      // Keep simulation controls locked if hardware was connected: no synthetic updates over stale feedback.
      pending = false; status.textContent = '本地连接已断开。若实物仍有扭矩请支撑；通信故障时准备切断外接电源。'; render();
      setTimeout(open, 1500);
    });
  }
  el('connectRealRobot').addEventListener('click', () => command(state.connected ? 'disconnect' : 'connect'));
  el('hardwareJoint').addEventListener('change', loadMap);
  el('hardwareSaveMap').addEventListener('click', () => command('configure', {
    id: selected(), direction: Number(el('hardwareDirection').value),
    min: el('hardwareMin').value === '' ? null : Number(el('hardwareMin').value),
    max: el('hardwareMax').value === '' ? null : Number(el('hardwareMax').value), verified: el('hardwareLimitsConfirmed').checked,
  }));
  el('hardwareArm').addEventListener('click', () => command('arm', { id: selected(), supported: el('hardwareSupported').checked }));
  el('hardwareJogMinus').addEventListener('click', () => command('move', { id: selected(), delta: -.5 }));
  el('hardwareJogPlus').addEventListener('click', () => command('move', { id: selected(), delta: .5 }));
  el('hardwareMove').addEventListener('click', () => {
    if (el('hardwareTarget').value === '') { status.textContent = '请填写目标角度'; return; }
    command('move', { id: selected(), angle: Number(el('hardwareTarget').value) });
  });
  el('hardwareStop').addEventListener('click', () => command('stop'));
  el('hardwareRelease').addEventListener('click', () => command('release', { supported: el('hardwareSupported').checked }));
  setInterval(() => { render(); if (socket?.readyState === WebSocket.OPEN) socket.send(JSON.stringify({ op: 'heartbeat' })); }, 500);
  open();
}
