import { DIRECTIONS, ZERO_OFFSETS_DEG, JOINT_LIMITS, STANDBY_ANGLES, GAMEPAD_MIN_SPEED, GAMEPAD_MAX_SPEED, assertTargetAngle, deviceFaults } from './hardwarePolicy.js';
export const COUNTS_PER_DEGREE = 4096 / 360;
export const DEFAULT_DIRECTIONS = DIRECTIONS;
export const JOINT_NAMES = ['底座旋转', '大臂抬升', '小臂弯曲', '手腕俯仰', '手腕旋转', '夹爪开合'];
export function rawAngle(raw, direction = 1, zeroOffsetDeg = 0) {
  if (!Number.isInteger(raw) || raw < 0 || raw > 4095) throw new Error('位置原始值无效');
  return ((raw - 2048) / COUNTS_PER_DEGREE * direction - zeroOffsetDeg) || 0;
}
export function jointAngle(raw, index) { return rawAngle(raw, DEFAULT_DIRECTIONS[index], ZERO_OFFSETS_DEG[index]); }
export function angleRaw(angle, direction, zeroOffsetDeg = 0) {
  if (typeof angle !== 'number' || !Number.isFinite(angle)) throw new Error('请输入有效角度');
  const raw = Math.round(2048 + (angle + zeroOffsetDeg) * COUNTS_PER_DEGREE * direction);
  if (raw < 0 || raw > 4095) throw new Error('目标角度超出舵机编码器可表示范围');
  return raw;
}
function outsideLimit(angle, i) {
  const [min,max] = JOINT_LIMITS[i];
  return angle < min || angle > max;
}
function targetPosition(angle, i) {
  assertTargetAngle(angle, i);
  try {
    const raw = angleRaw(angle, DEFAULT_DIRECTIONS[i], ZERO_OFFSETS_DEG[i]);
    const bounds = JOINT_LIMITS[i].map(a => 2048 + (a + ZERO_OFFSETS_DEG[i]) * COUNTS_PER_DEGREE * DEFAULT_DIRECTIONS[i]).sort((a,b) => a-b);
    // Only quantization is rounded inward. Out-of-limit input is rejected above.
    return Math.min(Math.floor(bounds[1]), Math.max(Math.ceil(bounds[0]), raw));
  }
  catch (error) { throw new Error(`${i + 1}号：${error.message}`); }
}
export function targetPositions(angles) {
  if (!Array.isArray(angles) || angles.length !== 6) throw new Error('请填写全部六个目标角度');
  return angles.map(targetPosition);
}

export class HardwareController {
  constructor(io, now = () => Date.now(), kinematics = null) {
    this.io = io; this.now = now; this.kinematics = kinematics;
    this.epoch = 0; this.planning = false; this.xyz = null; this.kinematicsError = null; this.readSequence = 0; this.appliedRead = 0; this.cartesianTarget = null; this.connected = false; this.running = false;
    this.samples = []; this.targets = null; this.updatedAt = 0; this.error = null;
    this.readDurationMs = 0; this.sampleIntervalMs = 0; this.readErrorCount = 0; this.lastReadFault = null;
    this.deviceFaults = []; this.faultGeneration = 0; this.faultKey = ''; this.stopWarning = null; this.hasIssuedMotion = false;
    this.pid = null; this.pidUpdatedAt = 0; this.lastActClip = null;
  }
  snapshot() {
    return { connected: this.connected, running: this.running, planning: this.planning, targets: this.targets,
      xyz_mm: this.xyz, kinematicsError: this.kinematicsError, cartesianTarget: this.cartesianTarget,
      updatedAt: this.updatedAt, error: this.error, deviceFaults: this.deviceFaults, faultGeneration: this.faultGeneration, stopWarning: this.stopWarning,
      pid: this.pid, pidUpdatedAt: this.pidUpdatedAt, lastActClip: this.lastActClip,
      readErrorCount: this.readErrorCount, lastReadFault: this.lastReadFault,
      readDurationMs: this.readDurationMs, sampleHz: this.updatedAt && this.now()-this.updatedAt <= 1000 && this.sampleIntervalMs > 0 ? 1000 / this.sampleIntervalMs : null,
      samples: this.samples.map(s => ({ ...s, angle: jointAngle(s.position, s.id - 1) })) };
  }
  async connect() {
    if (this.connected) throw new Error('已经连接');
    const result = await this.io.call('connect'); this.connected = true; this.readErrorCount = 0; this.lastReadFault = null;
    if (result?.pid) this.storePid(result.pid);
    try { await this.poll(); }
    catch (error) { await this.io.call('disconnect').catch(() => {}); this.connected = false; throw error; }
    return this.snapshot();
  }
  async poll({ calculatePosition = true, feedback = null } = {}) {
    if (!this.connected) return this.snapshot();
    try {
      const readVersion = ++this.readSequence;
      const started = performance.now();
      const data = feedback ? feedback.samples : await this.io.call('read');
      const receivedAt = feedback ? feedback.updatedAt : this.now();
      this.readDurationMs = feedback ? feedback.durationMs : performance.now() - started;
      if (!Array.isArray(data) || data.length !== 6 || new Set(data.map(x => x.id)).size !== 6) throw new Error('六个舵机反馈不完整');
      data.sort((a,b) => a.id-b.id);
      for (const s of data) {
        if (!Number.isInteger(s.id) || s.id < 1 || s.id > 6) throw new Error('反馈编号无效');
        rawAngle(s.position);
        if (!Number.isInteger(s.status) || s.status < 0 || s.status > 255 || ![0, 1].includes(s.torque)) throw new Error(`${s.id}号反馈格式异常`);
      }
      if (readVersion < this.appliedRead) return this.snapshot();
      this.appliedRead = readVersion;
      const interval = receivedAt - this.updatedAt;
      if (this.updatedAt && interval > 0) this.sampleIntervalMs = this.sampleIntervalMs ? .8 * this.sampleIntervalMs + .2 * interval : interval;
      this.samples = data; this.updatedAt = receivedAt; this.error = null; this.xyz = null;
      this.deviceFaults = deviceFaults(data);
      const faultKey = this.deviceFaults.map(f => `${f.id}:${f.code}`).join(',');
      const newFault = faultKey && faultKey !== this.faultKey;
      this.faultKey = faultKey;
      if (newFault) {
        this.faultGeneration++; this.cancelPlans();
        // Monitoring on Connect stays read-only. Cancel motion we issued, once per alarm episode.
        if (this.hasIssuedMotion) {
          try { await this.holdPosition(); } catch { /* Keep fresh telemetry and the unconfirmed-stop warning. */ }
        }
      }
      if (faultKey) this.error = this.deviceFaults.map(f => f.message).join('；') + '；报警未解除，请支撑并断电检查。';
      if (this.stopWarning) this.error = [this.error, this.stopWarning].filter(Boolean).join('；');
      if (this.running && this.targets && data.every(s => Math.abs(s.position - this.targets[s.id - 1]) <= 3)) this.running = false;
      if (calculatePosition && this.kinematics) {
        try {
          const position = await this.kinematics.calculate(data.map(s => jointAngle(s.position, s.id-1)), { hardware: true });
          if (readVersion === this.appliedRead) { this.xyz = position.xyz_mm; this.kinematicsError = null; }
        } catch (error) { if (readVersion === this.appliedRead) this.kinematicsError = error.message; }
      }
      return this.snapshot();
    } catch (error) {
      this.readErrorCount++; this.lastReadFault = { at: this.now(), error: error.message }; this.error = error.message;
      // Preserve motion/target state: a transient read fault must never disable Stop.
      throw error;
    }
  }
  cancelPlans() { this.epoch++; this.planning = false; this.gamepadTarget = null; }
  checkAction(epoch) {
    if (epoch !== this.epoch) { const error = new Error('目标已被停止或新的操作取消'); error.cancelled = true; throw error; }
  }
  assertNoDeviceFaults() {
    if (this.deviceFaults.length) throw new Error(this.deviceFaults.map(f => f.message).join('；') + '；未发送新目标');
  }
  storePid(data) {
    if (!Array.isArray(data?.rows) || data.rows.length !== 6 || new Set(data.rows.map(row => row.id)).size !== 6) throw new Error('六个舵机的PID反馈不完整');
    this.pid = data; this.pidUpdatedAt = this.now();
  }
  async pid_read() {
    if (!this.connected) throw new Error('请先连接机械臂');
    this.storePid(await this.io.call('pid_read')); return this.snapshot();
  }
  async changePid(op, values = {}) {
    if (!this.connected) throw new Error('请先连接机械臂');
    if (this.running || this.planning) throw new Error('请先点击停止，再修改或恢复PID');
    if (op === 'pid_set' && (Object.keys(values).sort().join(',') !== 'D,I,P' || Object.values(values).some(v => !Number.isInteger(v) || v < 0 || v > 254))) throw new Error('P、I、D必须为0～254的整数');
    const epoch = ++this.epoch;
    if (op === 'pid_set') { await this.poll({ calculatePosition: false }); this.assertNoDeviceFaults(); this.checkAction(epoch); }
    let data;
    // Changing gains also affects energized joints, even without a new position command.
    this.hasIssuedMotion = true;
    try { data = await this.io.call(op, values); }
    catch (error) {
      // A timed-out write may have taken effect; never display the old values as confirmed.
      this.pid = { rows: [], baseline: this.pid?.baseline || [], errors: [error.message], verified: false };
      try { await this.pid_read(); } catch { /* Keep values explicitly unknown. */ }
      throw error;
    }
    this.storePid(data); this.checkAction(epoch);
    if (!data.verified) throw new Error(`PID未全部确认：${(data.errors || []).join('；') || '请读取当前值或恢复连接时参数'}`);
    try { await this.poll({ calculatePosition: false }); } catch { /* PID readback and motion telemetry have separate status. */ }
    return this.snapshot();
  }
  async pid_set(values) { return this.changePid('pid_set', values); }
  async pid_restore() { return this.changePid('pid_restore'); }
  async executePositions(positions, epoch, speeds = Array(6).fill(20)) {
    this.checkAction(epoch); this.assertNoDeviceFaults(); this.targets = positions; this.hasIssuedMotion = true;
    try {
      await this.io.call('run', { positions, speeds_deg_s: speeds });
      this.checkAction(epoch); this.running = true; this.stopWarning = null;
      await this.poll(); this.checkAction(epoch); return this.snapshot();
    } catch (error) {
      if (!error.cancelled && epoch === this.epoch) {
        this.error = error.message;
        if (error.motionUncertain !== false) this.running = true;
        // An alarm can appear between preflight and the write. Refresh and handle it too.
        try { await this.poll({ calculatePosition: false }); } catch { /* Report the original write failure. */ }
        if (!this.deviceFaults.length) this.error = error.message;
      }
      throw error;
    }
  }
  async run({ angles, speed_deg_s = 20 }) {
    const positions = targetPositions(angles);
    if (typeof speed_deg_s !== 'number' || !Number.isFinite(speed_deg_s) || speed_deg_s <= 0 || speed_deg_s > 180) throw new Error('关节速度无效');
    if (!this.connected) throw new Error('请先连接机械臂');
    this.gamepadTarget = null;
    const epoch = ++this.epoch; this.planning = false; this.cartesianTarget = null;
    await this.poll({ calculatePosition: false });
    this.assertNoDeviceFaults();
    return this.executePositions(positions, epoch, Array(6).fill(speed_deg_s));
  }
  async runActTarget(angles) {
    if(!Array.isArray(angles)||angles.length!==6||angles.some(value=>!Number.isFinite(value)))throw new Error('ACT返回的六轴目标有误');
    if(!this.connected)throw new Error('请先连接机械臂');
    if(!this.updatedAt||this.now()-this.updatedAt>500)throw new Error('ACT从臂反馈已过期');
    this.assertNoDeviceFaults();
    const epoch=++this.epoch;this.planning=false;this.targets=null;this.cartesianTarget=null;
    // A learned policy can overshoot an application limit by a fraction of a
    // degree. Clamp that axis and keep running instead of aborting the whole
    // run; the UI reports which axes were clamped.
    const clamped=angles.map((value,index)=>Math.min(JOINT_LIMITS[index][1],Math.max(JOINT_LIMITS[index][0],value)));
    const clips=angles.flatMap((value,index)=>value===clamped[index]?[]:[{joint:index+1,requested:value,applied:clamped[index]}]);
    this.lastActClip=clips.length?{at:this.now(),clips}:null;
    const positions=targetPositions(clamped);
    await this.io.call('act_target',{angles:clamped,live:this.samples});
    this.checkAction(epoch);
    this.targets=positions;this.hasIssuedMotion=true;this.running=true;
    return this.poll({calculatePosition:false});
  }
  async standby({ speed_deg_s = 20 } = {}) {
    // Fixed joint target, independent of editable fields, XYZ and IK initial bounds.
    return this.run({ angles: [...STANDBY_ANGLES], speed_deg_s });
  }
  async run_xyz({ target_xyz_mm: target, continuous = false, speed_mm_s = 20, joint_speed_cap_deg_s = 60 }) {
    if (!Array.isArray(target) || target.length !== 3 || target.some(v => typeof v !== 'number' || !Number.isFinite(v))) throw new Error('XYZ需要三个有限数字，单位mm');
    if (!this.connected) throw new Error('请先连接机械臂');
    if (!this.kinematics) throw new Error('运动学服务未启动');
    if (typeof speed_mm_s !== 'number' || !Number.isFinite(speed_mm_s) || speed_mm_s <= 0 || speed_mm_s > 500) throw new Error('末端速度无效');
    if (typeof joint_speed_cap_deg_s !== 'number' || !Number.isFinite(joint_speed_cap_deg_s) || joint_speed_cap_deg_s <= 0 || joint_speed_cap_deg_s > 180) throw new Error('末端动作的关节速度上限无效');
    this.gamepadTarget = null;
    const epoch = ++this.epoch; this.planning = true;
    try {
      await this.poll({ calculatePosition: false }); this.assertNoDeviceFaults(); this.checkAction(epoch);
      const initial = this.samples.map(s => jointAngle(s.position, s.id-1));
      try { targetPositions(initial); }
      catch (error) { throw new Error(`当前姿态超出软件限位：${error.message}；请支撑并断电调整，未发送目标`); }
      const initialPosition = await this.kinematics.calculate(initial, { hardware: true });
      this.checkAction(epoch);
      const solution = await this.kinematics.inverse(target, initial, true, { hardware: true, continuous });
      this.checkAction(epoch);
      if (!solution.success) throw new Error(`逆解未达到目标，最好误差 ${Number(solution.error).toFixed(2)} mm，未发送运动指令`);
      const positions = targetPositions(solution.angles_deg);
      const quantizedAngles = positions.map((p,i) => jointAngle(p, i));
      const predicted = await this.kinematics.calculate(quantizedAngles, { hardware: true });
      this.checkAction(epoch);
      const error = Math.hypot(...target.map((v,i) => v-predicted.xyz_mm[i]));
      if (!Number.isFinite(error) || error > 2) throw new Error('编码器量化后的目标误差超过2mm，未发送运动指令');
      this.cartesianTarget = [...target]; this.planning = false;
      const distance = Math.hypot(...target.map((v,i) => v-initialPosition.xyz_mm[i]));
      const deltas = quantizedAngles.map((q,i) => Math.abs(q-initial[i]));
      const duration = Math.max(.02, distance/speed_mm_s, Math.max(...deltas)/joint_speed_cap_deg_s);
      const speeds = deltas.map(delta => Math.min(joint_speed_cap_deg_s, Math.max(.1, delta/duration)));
      const state = await this.executePositions(positions, epoch, speeds);
      return { ...state, inverseResult: { predicted_xyz_mm: predicted.xyz_mm, error_mm: error, angles_deg: quantizedAngles } };
    } finally { if (epoch === this.epoch) this.planning = false; }
  }
  async run_gamepad({ direction, gripper, speed_mm_s: speed }) {
    if (!Array.isArray(direction) || direction.length !== 3 || !direction.every(Number.isFinite) ||
        Math.hypot(...direction) > 1 + 1e-9 || ![-1,0,1].includes(gripper) ||
        !Number.isFinite(speed) || speed < GAMEPAD_MIN_SPEED || speed > GAMEPAD_MAX_SPEED) throw new Error('手柄控制参数无效');
    if (!this.connected) throw new Error('请先连接机械臂');
    if (!this.kinematics) throw new Error('运动学服务未启动');
    const epoch = ++this.epoch;
    this.planning = true;
    try {
      await this.poll({ calculatePosition: false });
      this.assertNoDeviceFaults();
      this.checkAction(epoch);
      const measuredRaw = this.samples.map(sample => sample.position);
      const measured = measuredRaw.map(jointAngle);
      const outside = measured.some(outsideLimit);
      const limited = message => {
        this.gamepadTarget = null;
        this.planning = false;
        return {...this.snapshot(), gamepadLimit:message};
      };

      const previous = this.gamepadTarget;
      const continuing = !outside && previous && previous.gripper === gripper &&
        direction.every((value,i) => Math.abs(value-previous.direction[i]) < .025);
      const referenceRaw = continuing ? previous.positions : measuredRaw;
      // Keep the commanded pose close to actual feedback, even if an input is held down.
      if (continuing && referenceRaw.some((raw,i) => Math.abs(raw-measuredRaw[i]) > 8)) {
        if (this.now()-previous.sentAt > 850) {
          return limited('机械臂未跟上目标，请检查是否受阻。');
        }
        return {...this.snapshot(), gamepadWaiting:true};
      }

      const seed = referenceRaw.map(jointAngle);
      const stepSeconds = .15;
      const gripSpeed = 12;
      if (gripper > 0 && seed[5] < JOINT_LIMITS[5][1]) seed[5] = Math.min(JOINT_LIMITS[5][1], seed[5] + gripSpeed*stepSeconds);
      if (gripper < 0 && seed[5] > 0) seed[5] = Math.max(0, seed[5] - gripSpeed*stepSeconds);
      const stepMm = direction.map(value => value*speed*stepSeconds);
      const translating = direction.some(value => value !== 0);
      let goal = {angles_deg:seed, limited:false};
      if (outsideLimit(seed[5], 5)) return limited('夹爪已超出限位，请朝限位范围内开合。');
      seed[5] = jointAngle(targetPosition(seed[5], 5), 5);
      if (translating) {
        goal = await this.kinematics.gamepadStep(seed, stepMm, continuing && gripper === 0 ? previous.lineXyz : undefined);
      }
      this.checkAction(epoch);
      if (goal.limited || goal.angles_deg.some(outsideLimit)) {
        return limited('这个方向无法在限位内移动。可直接改按其他方向。');
      }
      const positions = targetPositions(goal.angles_deg);
      this.planning = false;
      if (positions.every((raw,i) => raw === referenceRaw[i])) {
        return limited('当前方向没有可执行的步进。可直接改按其他方向。');
      }
      const quantized = positions.map(jointAngle);
      this.cartesianTarget = translating ? [...goal.xyz_mm] : null;
      const distances = quantized.map((angle,i) => Math.abs(angle-measured[i]));
      const duration = Math.max(stepSeconds, ...distances.map(delta => delta/12));
      const speeds = distances.map(delta => Math.max(.1, delta/duration));
      this.gamepadTarget = {positions, direction, gripper, lineXyz:goal.line_xyz_mm, sentAt:this.now()};
      const result = await this.executePositions(positions, epoch, speeds);
      return {...result, ...(translating ? {inverseResult:{predicted_xyz_mm:goal.xyz_mm, error_mm:goal.error_mm, angles_deg:quantized}} : {})};
    } finally { if (epoch === this.epoch) this.planning = false; }
  }
  async holdPosition() {
    this.cancelPlans();
    if (!this.connected) throw new Error('请先连接机械臂');
    try {
      await this.io.call('stop'); this.running = false; this.targets = null; this.cartesianTarget = null;
      this.stopWarning = null;
    } catch (error) { this.stopWarning = `停止未完全确认：${error.message}`; this.error = this.stopWarning; throw new Error(this.stopWarning); }
  }
  async stop() {
    let failure;
    try { await this.holdPosition(); } catch (error) { failure = error; }
    // Do not wait behind IK, or discard valid alarming feedback after a failed hold.
    try { await this.poll({ calculatePosition: false }); } catch (error) { failure ||= error; }
    if (failure) {
      this.stopWarning = `停止未完全确认：${failure.message.replace(/^停止未完全确认：/, '')}`;
      this.error = [...this.deviceFaults.map(f => f.message), this.stopWarning].join('；');
      throw new Error(this.error);
    }
    return this.snapshot();
  }
  async disconnect() {
    this.cancelPlans();
    if (this.running) await this.stop();
    await this.io.call('disconnect'); this.connected = false; this.updatedAt = 0; this.samples = [];
    this.running = false; this.targets = null; this.xyz = null; this.cartesianTarget = null; this.sampleIntervalMs = 0; this.readDurationMs = 0;
    this.deviceFaults = []; this.faultKey = ''; this.stopWarning = null; this.hasIssuedMotion = false; this.error = null;
    this.pid = null; this.pidUpdatedAt = 0;
    return this.snapshot();
  }
}
