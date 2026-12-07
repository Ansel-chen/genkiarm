import { hardwareState, requestHardware, setHardwareMessage } from './hardwarePanel.js';
import { motionBlockReason } from './hardwarePolicy.js';

const DEADZONE = .15;
const MOTION_BUTTONS = [0,1,2,3,6,7];

// W3C Standard Gamepad indices for the Xbox layout.
export function gamepadMotion(pad) {
  const pressed = index => Boolean(pad.buttons[index]?.pressed);
  const x = Number(pressed(3)) - Number(pressed(0)); // Y forward, A back
  const y = Number(pressed(2)) - Number(pressed(1)); // X left, B right
  const stick = -(pad.axes[1] || 0);
  const z = Math.sign(stick) * Math.max(0, (Math.abs(stick)-DEADZONE)/(1-DEADZONE));
  const divisor = Math.max(1, Math.hypot(x,y,z));
  const gripper = Number(pressed(6)) - Number(pressed(7)); // LT open, RT close
  return { direction:[x/divisor,y/divisor,z/divisor], gripper };
}

function standardGamepad() {
  const pads = Array.from(navigator.getGamepads?.() ?? []).filter(pad =>
    pad?.connected && pad.mapping === 'standard' && pad.axes.length >= 2 && pad.buttons.length >= 8);
  return pads.find(pad => /xbox|x-box|045e/i.test(pad.id)) ?? (pads.length === 1 ? pads[0] : null);
}

export function setupGamepadCartesianControls({
  getState = hardwareState,
  send = requestHardware,
  reportError = setHardwareMessage,
  getPad = standardGamepad,
} = {}) {
  const mode = document.getElementById('hardwareMode');
  const speed = document.getElementById('hardwareSpeed');
  const status = document.getElementById('hardwareGamepadStatus');
  const xyz = ['X','Y','Z'].map(axis => document.getElementById(`hardware${axis}`));
  let padKey, armed = false, active = false, pending = false, stopping = false;
  let generation = 0, lastSent = -Infinity;

  function finishMotion(stop) {
    const wasActive = active;
    active = false;
    const state = getState();
    if (stop && wasActive && state.online && state.connected && !stopping) {
      stopping = true;
      void send('stop').catch(error => reportError(error.message)).finally(() => { stopping = false; });
    }
  }

  function cancel(stop) {
    armed = false;
    generation++;
    finishMotion(stop);
  }

  const blur = () => cancel(true);
  const visibility = () => { if (document.hidden) blur(); };
  const disconnected = event => { if (padKey?.startsWith(`${event.gamepad.index}:`)) blur(); };
  const stopped = () => cancel(false);
  window.addEventListener('blur', blur);
  window.addEventListener('gamepaddisconnected', disconnected);
  window.addEventListener('hardware-stop', stopped);
  window.addEventListener('hardware-mode-change', stopped);
  document.addEventListener('visibilitychange', visibility);

  function message(text) {
    if (status.textContent !== text) status.textContent = text;
  }

  return {
    update(time) {
      if (mode.value !== 'gamepad') return;
      const pad = getPad();
      if (!pad) {
        if (padKey !== undefined) cancel(true);
        padKey = undefined;
        message('等待手柄。请在此页面按一下手柄按键。');
        return;
      }
      const key = `${pad.index}:${pad.id}`;
      if (padKey !== key) {
        cancel(true);
        padKey = key;
      }
      const state = getState();
      if (!state.connected || !state.online || state.teaching || !state.updatedAt || state.stopWarning ||
          motionBlockReason(state) || document.hidden || !document.hasFocus()) {
        if (armed || active) cancel(true);
        message('手柄已识别。连接机械臂并保持页面在前台后可操作。');
        return;
      }
      const { direction, gripper } = gamepadMotion(pad);
      const hasInput = gripper !== 0 || direction.some(value => value !== 0);
      if (!hasInput) {
        if (active) cancel(true);
        armed = !MOTION_BUTTONS.some(index => pad.buttons[index]?.pressed) &&
                Math.abs(pad.axes[1]) <= DEADZONE;
        message(armed ? '手柄已就绪。' : '请松开按键和扳机，并将左摇杆回中。');
        return;
      }
      if (!armed) {
        message('请松开按键和扳机，并将左摇杆回中。');
        return;
      }
      if (pending || stopping || time-lastSent < 100) return;
      const token = generation;
      const wasActive = active;
      lastSent = time;
      pending = true;
      active = true;
      void send('run_gamepad', { direction, gripper, speed_mm_s:Number(speed.value) }).then(result => {
        if (token !== generation) return;
        if (result?.gamepadLimit) {
          active = wasActive;
          finishMotion(true);
          message(result.gamepadLimit);
          return;
        }
        message(result?.gamepadWaiting ? '正在跟随上一目标。' : '手柄控制中。');
        const target = result?.cartesianTarget ?? result?.xyz_mm;
        if (target) xyz.forEach((field,i) => { field.value = target[i].toFixed(2); });
      }).catch(error => {
        if (token !== generation) return;
        cancel(!error.cancelled);
        if (!error.cancelled) reportError(error.message);
      }).finally(() => { pending = false; });
    },
  };
}
