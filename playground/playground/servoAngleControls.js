import { MathUtils } from 'three';

// 使用明确的关节名称，保证编号始终从底座到夹爪，不依赖 URDF 对象顺序。
export const SERVO_JOINTS = [
  { name: 'Rotation', label: '1 号 · 底座旋转' },
  { name: 'Rotation2', label: '2 号 · 大臂' },
  { name: 'Rotation3', label: '3 号 · 小臂' },
  { name: 'Rotation4', label: '4 号 · 腕部俯仰' },
  { name: 'Rotation5', label: '5 号 · 腕部旋转' },
  { name: 'Rotation6', label: '6 号 · 夹爪' },
];

export function setupServoAngleControls(robot, canControl = () => true) {
  const form = document.getElementById('servoAngleForm');
  const fields = document.getElementById('servoAngleFields');
  const status = document.getElementById('servoAngleStatus');
  const rows = document.getElementById('servoAngleRows');
  const joints = SERVO_JOINTS.map(({ name }) => robot.joints[name]);
  if (joints.some(joint => !joint || joint.jointType !== 'revolute')) {
    status.textContent = '模型缺少所需的六个旋转关节，无法控制。';
    return { update() {}, cancel() {}, applyAngles() { throw new Error('模型关节未就绪。'); } };
  }

  let targets = null;
  let previousTime;
  let wasEnabled = true;
  rows.innerHTML = SERVO_JOINTS.map(({ label }, index) => `
    <div class="servo-angle-row">
      <div class="servo-angle-heading">
        <label for="servo-angle-${index + 1}">${label}</label>
        <span>当前 <output id="servo-current-${index + 1}">0.0</output>°</span>
      </div>
      <div class="servo-angle-inputs">
        <input type="range" id="servo-slider-${index + 1}" min="-90" max="90" step="0.1" value="0" aria-label="${label}目标角度滑块">
        <input type="number" id="servo-angle-${index + 1}" min="-90" max="90" step="0.1" value="0" required aria-label="${label}目标角度">
        <span>°</span>
      </div>
    </div>
  `).join('');

  const numbers = joints.map((_, index) => document.getElementById(`servo-angle-${index + 1}`));
  const sliders = joints.map((_, index) => document.getElementById(`servo-slider-${index + 1}`));
  const currentOutputs = joints.map((_, index) => document.getElementById(`servo-current-${index + 1}`));
  const setStatus = message => { status.textContent = message; };
  function updateReadouts() {
    joints.forEach((joint, index) => {
      const degrees = MathUtils.radToDeg(joint.angle);
      currentOutputs[index].value = (Math.abs(degrees) < 0.05 ? 0 : degrees).toFixed(1);
    });
  }

  numbers.forEach((input, index) => {
    input.value = sliders[index].value = MathUtils.radToDeg(joints[index].angle).toFixed(1);
    input.addEventListener('input', () => {
      if (input.validity.valid) sliders[index].value = input.value;
      setStatus('角度已编辑，点击“执行角度”开始运动。');
    });
    sliders[index].addEventListener('input', () => {
      input.value = sliders[index].value;
      setStatus('角度已编辑，点击“执行角度”开始运动。');
    });
  });

  function moveTo(values) {
    if (!canControl()) return;
    // 整组验证后再运动，非法输入不会导致部分关节先动。
    if (values.some(value => !Number.isFinite(value) || value < -90 || value > 90)) {
      setStatus('请输入 -90° 到 90° 之间的有效角度。');
      return;
    }
    targets = values.map(value => MathUtils.degToRad(value));
    setStatus('机械臂正在运动到目标角度…');
  }

  form.addEventListener('submit', event => {
    event.preventDefault();
    if (form.reportValidity()) moveTo(numbers.map(input => input.valueAsNumber));
  });
  form.addEventListener('invalid', () => {
    setStatus('请填写全部六个角度，范围 -90°～90°，最多一位小数。');
  }, true);
  document.getElementById('resetServoAngles').addEventListener('click', () => {
    numbers.forEach((input, index) => { input.value = sliders[index].value = '0'; });
    moveTo(joints.map(() => 0));
  });

  fields.disabled = false;
  setStatus('设置六个目标角度后点击“执行角度”，范围 -90°～90°。');

  return {
    applyAngles(values, { smooth = false } = {}) {
      if (!canControl()) throw new Error('已连接真实机械臂，仿真角度控制已暂停。');
      if (!Array.isArray(values) || values.length !== 6 || values.some(value => !Number.isFinite(value) || value < -90 || value > 90)) {
        throw new Error('需要六个 -90°～90° 之间的有效角度。');
      }
      values.forEach((value, index) => { numbers[index].value = sliders[index].value = value.toFixed(1); });
      if (smooth) {
        moveTo(values);
      } else {
        targets = null;
        joints.forEach((joint, index) => joint.setJointValue(MathUtils.degToRad(values[index])));
        robot.updateMatrixWorld(true);
        updateReadouts();
        setStatus('已应用 Python 发送的目标角度。');
      }
    },
    cancel(message = '角度运动已由键盘控制接管。') {
      if (targets) {
        targets = null;
        setStatus(message);
      }
    },
    update(time) {
      // 使用经过时间控制速度，避免显示器帧率改变运动速度。
      const delta = previousTime === undefined ? 0 : Math.min((time - previousTime) / 1000, 0.1);
      previousTime = time;
      const enabled = canControl();
      fields.disabled = !enabled;
      if (enabled !== wasEnabled) {
        targets = null;
        setStatus(enabled ? '可设置仿真目标角度。' : '已连接真实机械臂；断开后可使用仿真角度控制。');
        wasEnabled = enabled;
      }
      if (targets && enabled) {
        const speed = Number(document.getElementById('speedControl').value) * 60;
        const step = MathUtils.degToRad(speed) * delta;
        let reached = true;
        joints.forEach((joint, index) => {
          const difference = targets[index] - joint.angle;
          const next = Math.abs(difference) <= step
            ? targets[index]
            : joint.angle + Math.sign(difference) * step;
          joint.setJointValue(next);
          if (Math.abs(targets[index] - joint.angle) > 1e-8) reached = false;
        });
        if (reached) {
          targets = null;
          setStatus('已到达全部目标角度。');
        }
      }
      updateReadouts();
    },
  };
}
