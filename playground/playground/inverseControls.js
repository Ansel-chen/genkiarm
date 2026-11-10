import { AxesHelper, Mesh, MeshBasicMaterial, SphereGeometry } from 'three';

export function setupInverseControls({ robot, angleControls, readAngles, request, canControl }) {
  const form = document.getElementById('inverseTargetForm');
  const inputs = ['X', 'Y', 'Z'].map(axis => document.getElementById(`target${axis}`));
  const status = document.getElementById('inverseStatus');
  const errorOutput = document.getElementById('targetError');
  const go = document.getElementById('moveToTarget');
  const hold = document.getElementById('holdTip');
  const stop = document.getElementById('stopInverse');
  const current = document.getElementById('useCurrentTarget');
  const motionMode = document.getElementById('fixedTipMode');
  const axes = new AxesHelper(0.055);
  axes.setColors(0xff6b6b, 0x6bff9b, 0x71b7ff);
  axes.name = 'finger-tip-orientation-axes';
  axes.material.depthTest = false;
  axes.material.toneMapped = false;
  axes.renderOrder = 11;
  axes.visible = false;
  robot.links.zhua.add(axes);
  const marker = new Mesh(new SphereGeometry(0.006, 16, 12), new MeshBasicMaterial({
    color: 0xffbb55, wireframe: true, depthTest: false, transparent: true, opacity: 0.9,
  }));
  marker.name = 'inverse-target-marker';
  marker.renderOrder = 9;
  marker.visible = false;
  robot.add(marker); // 使用 Base 坐标，随整台机器人做相同的显示变换。
  let generation = 0;
  let mode = 'idle';
  let target;
  let solution;
  let trajectory;
  let started;
  let lastPosition;

  function message(text, state = 'normal') {
    status.textContent = text;
    status.dataset.state = state;
  }

  function cancel(text, stopMotion = false) {
    const active = mode !== 'idle';
    if (stopMotion && mode === 'reaching') angleControls.cancel('逆解运动已停止。');
    generation += 1;
    mode = 'idle';
    trajectory = undefined;
    axes.visible = false;
    if (active && text) message(text);
  }

  function setTarget(xyz, fill = false) {
    target = [...xyz];
    marker.position.set(...xyz.map(value => value / 1000));
    marker.visible = true;
    errorOutput.value = lastPosition
      ? Math.hypot(...lastPosition.map((value, index) => value - target[index])).toFixed(3) : '—';
    if (fill) inputs.forEach((input, index) => { input.value = xyz[index].toFixed(3); });
  }

  function begin(text) {
    cancel(undefined, true);
    angleControls.cancel('已切换到逆解控制。');
    mode = 'planning';
    message(text);
    return generation;
  }

  form.addEventListener('submit', async event => {
    event.preventDefault();
    if (!canControl() || !form.reportValidity()) return;
    const xyz = inputs.map(input => input.valueAsNumber);
    const token = begin('正在迭代求解目标位置…');
    setTarget(xyz);
    try {
      const result = await request('solve_ik', {
        target_xyz_mm: xyz, angles: readAngles(),
        keep_gripper: document.getElementById('keepGripper').checked,
      });
      if (token !== generation || !canControl()) return;
      if (!result.success) {
        mode = 'idle';
        message(`未达到目标，本次搜索最好误差为 ${result.error.toFixed(3)} mm；模型未移动。可调整目标或取消保持夹爪开合。`, 'warning');
        return;
      }
      solution = result.angles_deg;
      angleControls.applyAngles(solution, { smooth: true });
      mode = 'reaching';
      message(`逆解成功，正在前往目标；预计终点误差 ${result.error.toFixed(3)} mm。`);
    } catch (error) {
      if (token !== generation) return;
      mode = 'idle';
      message(error.message, 'warning');
    }
  });

  current.addEventListener('click', async () => {
    if (!canControl()) return;
    const token = begin('正在读取当前位置…');
    try {
      const result = await request('get_position', { angles: readAngles() });
      if (token !== generation) return;
      setTarget(result.xyz_mm, true);
      mode = 'idle';
      errorOutput.value = '0.000';
      message('已将当前指尖位置填入目标。');
    } catch (error) {
      if (token !== generation) return;
      mode = 'idle';
      message(error.message, 'warning');
    }
  });

  hold.addEventListener('click', async () => {
    if (!canControl()) return;
    const motion = motionMode.value;
    const token = begin(motion === 'orientation' ? '正在规划指尖固定、夹爪朝向绕动轨迹…' : '正在检查当前位置的固定指尖活动空间…');
    try {
      const result = await request('plan_fixed_tip', { angles: readAngles(), motion });
      if (token !== generation || !canControl()) return;
      if (!result.available) {
        mode = 'idle';
        message(`${result.message} 可先尝试目标 (100, 50, 350) mm。`, 'warning');
        return;
      }
      setTarget(result.target_xyz_mm, true);
      trajectory = result;
      started = performance.now();
      mode = 'holding';
      if (motion === 'orientation') {
        axes.position.set(...result.tip_offset_m);
        axes.visible = true;
        message(`指尖固定，夹爪朝向闭合绕动：朝向变化可达 ${result.max_orientation_change_deg.toFixed(1)}°，指向变化 ${result.max_direction_change_deg.toFixed(1)}°，规划取样最大误差约 ${result.max_sampled_error_mm.toFixed(3)} mm。`);
      } else {
        message(`已锁定指尖并循环摆臂：大臂活动 ${result.amplitude_deg}°，规划取样最大误差 ${result.max_sampled_error_mm.toFixed(3)} mm。`);
      }
    } catch (error) {
      if (token !== generation) return;
      mode = 'idle';
      message(error.message, 'warning');
    }
  });

  stop.addEventListener('click', () => cancel('已停止，保持当前姿态。', true));
  motionMode.addEventListener('change', () => cancel('已切换动作模式，请重新锁定指尖。', true));
  document.getElementById('servoAngleForm').addEventListener('submit', () => cancel('手动角度已接管。'));
  document.getElementById('resetServoAngles').addEventListener('click', () => cancel('归零操作已接管。'));

  return {
    cancel,
    onPosition(result) {
      lastPosition = [...result.xyz_mm];
      if (!target) return;
      const error = Math.hypot(...result.xyz_mm.map((value, index) => value - target[index]));
      errorOutput.value = error.toFixed(3);
      if (mode === 'holding' && error > 0.5) {
        cancel(undefined, true);
        message(`指尖误差 ${error.toFixed(3)} mm 超过 0.5 mm，已停止固定点动作。`, 'warning');
      } else if (mode === 'reaching'
        && result.angles.every((value, index) => Math.abs(value - solution[index]) < 0.001)
        && readAngles().every((value, index) => Math.abs(value - solution[index]) < 0.001)) {
        mode = 'idle';
        message(error <= 1 ? `已到达目标，实际误差 ${error.toFixed(3)} mm。` : `已停止在求得姿态，实际误差 ${error.toFixed(3)} mm。`, error <= 1 ? 'normal' : 'warning');
      }
    },
    update(time) {
      const allowed = canControl();
      if (!allowed && mode !== 'idle') cancel('真实机械臂已连接，逆解仿真已暂停。', true);
      go.disabled = hold.disabled = current.disabled = !allowed || mode === 'planning';
      stop.disabled = mode === 'idle';
      if (mode !== 'holding' || !allowed) return;
      const frames = trajectory.frames;
      const phase = ((time - started) / 1000 % trajectory.duration_s) / trajectory.duration_s * (frames.length - 1);
      const index = Math.floor(Math.max(0, phase));
      const alpha = Math.max(0, phase - index);
      const a = frames[index], b = frames[Math.min(index + 1, frames.length - 1)];
      angleControls.applyAngles(a.map((value, i) => value + (b[i] - value) * alpha));
    },
  };
}
