import { DIRECTIONS, STANDBY_ANGLES, assertTargetAngle, deviceFaults } from './hardwarePolicy.js';
export const COUNTS_PER_DEGREE = 4096 / 360;
export const DEFAULT_DIRECTIONS = DIRECTIONS;
export const JOINT_NAMES = ['底座旋转', '大臂抬升', '小臂弯曲', '手腕俯仰', '手腕旋转', '夹爪开合'];
export function rawAngle(raw, direction = 1) {
  if (!Number.isInteger(raw) || raw < 0 || raw > 4095) throw new Error('位置原始值无效');
  return ((raw - 2048) / COUNTS_PER_DEGREE * direction) || 0;
}
export function angleRaw(angle, direction) {
  if (typeof angle !== 'number' || !Number.isFinite(angle)) throw new Error('请输入有效角度');
  const raw = Math.round(2048 + angle * COUNTS_PER_DEGREE * direction);
  if (raw < 0 || raw > 4095) throw new Error('目标角度超出舵机编码器可表示范围');
  return raw;
}
export function targetPositions(angles) {
  if (!Array.isArray(angles) || angles.length !== 6) throw new Error('请填写全部六个目标角度');
  return angles.map((angle, i) => {
    assertTargetAngle(angle, i);
    try { return angleRaw(angle, DEFAULT_DIRECTIONS[i]); }
    catch (error) { throw new Error(`${i + 1}号：${error.message}`); }
  });
}
export class HardwareController {
  constructor(io, now = () => Date.now(), kinematics = null) {
    this.io = io; this.now = now; this.kinematics = kinematics;
    this.epoch = 0; this.planning = false; this.xyz = null; this.kinematicsError = null; this.readSequence = 0; this.appliedRead = 0; this.cartesianTarget = null; this.connected = false; this.running = false;
    this.samples = []; this.targets = null; this.updatedAt = 0; this.error = null;
    this.readDurationMs = 0; this.sampleIntervalMs = 0; this.readErrorCount = 0; this.lastReadFault = null;
    this.deviceFaults = []; this.faultGeneration = 0; this.faultKey = ''; this.stopWarning = null; this.hasIssuedMotion = false;
  }
  snapshot() {
    return { connected: this.connected, running: this.running, planning: this.planning, targets: this.targets,
      xyz_mm: this.xyz, kinematicsError: this.kinematicsError, cartesianTarget: this.cartesianTarget,
      updatedAt: this.updatedAt, error: this.error, deviceFaults: this.deviceFaults, faultGeneration: this.faultGeneration, stopWarning: this.stopWarning,
      readErrorCount: this.readErrorCount, lastReadFault: this.lastReadFault,
      readDurationMs: this.readDurationMs, sampleHz: this.updatedAt && this.now()-this.updatedAt <= 1000 && this.sampleIntervalMs > 0 ? 1000 / this.sampleIntervalMs : null,
      samples: this.samples.map(s => ({ ...s, angle: rawAngle(s.position, DEFAULT_DIRECTIONS[s.id - 1]) })) };
  }
  async connect() {
    if (this.connected) throw new Error('已经连接');
    await this.io.call('connect'); this.connected = true; this.readErrorCount = 0; this.lastReadFault = null;
    try { await this.poll(); }
    catch (error) { await this.io.call('disconnect').catch(() => {}); this.connected = false; throw error; }
    return this.snapshot();
  }
  async poll({ calculatePosition = true } = {}) {
    if (!this.connected) return this.snapshot();
    try {
      const readVersion = ++this.readSequence;
      const started = performance.now(); const data = await this.io.call('read');
      this.readDurationMs = performance.now() - started;
      if (!Array.isArray(data) || data.length !== 6 || new Set(data.map(x => x.id)).size !== 6) throw new Error('六个舵机反馈不完整');
      data.sort((a,b) => a.id-b.id);
      for (const s of data) {
        if (!Number.isInteger(s.id) || s.id < 1 || s.id > 6) throw new Error('反馈编号无效');
        rawAngle(s.position);
        if (!Number.isInteger(s.status) || s.status < 0 || s.status > 255 || ![0, 1].includes(s.torque)) throw new Error(`${s.id}号反馈格式异常`);
      }
      if (readVersion < this.appliedRead) return this.snapshot();
      this.appliedRead = readVersion;
      const receivedAt = this.now(); const interval = receivedAt - this.updatedAt;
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
          const position = await this.kinematics.calculate(data.map(s => rawAngle(s.position, DEFAULT_DIRECTIONS[s.id-1])), { hardware: true });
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
  cancelPlans() { this.epoch++; this.planning = false; }
  checkAction(epoch) {
    if (epoch !== this.epoch) { const error = new Error('目标已被停止或新的操作取消'); error.cancelled = true; throw error; }
  }
  assertNoDeviceFaults() {
    if (this.deviceFaults.length) throw new Error(this.deviceFaults.map(f => f.message).join('；') + '；未发送新目标');
  }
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
    const epoch = ++this.epoch; this.planning = false; this.cartesianTarget = null;
    await this.poll({ calculatePosition: false });
    this.assertNoDeviceFaults();
    return this.executePositions(positions, epoch, Array(6).fill(speed_deg_s));
  }
  async standby({ speed_deg_s = 20 } = {}) {
    // Fixed joint target, independent of editable fields, XYZ and IK initial bounds.
    return this.run({ angles: [...STANDBY_ANGLES], speed_deg_s });
  }
  async run_xyz({ target_xyz_mm: target, continuous = false, speed_mm_s = 20 }) {
    if (!Array.isArray(target) || target.length !== 3 || target.some(v => typeof v !== 'number' || !Number.isFinite(v))) throw new Error('XYZ需要三个有限数字，单位mm');
    if (!this.connected) throw new Error('请先连接机械臂');
    if (!this.kinematics) throw new Error('运动学服务未启动');
    if (typeof speed_mm_s !== 'number' || !Number.isFinite(speed_mm_s) || speed_mm_s <= 0 || speed_mm_s > 500) throw new Error('末端速度无效');
    const epoch = ++this.epoch; this.planning = true;
    try {
      await this.poll({ calculatePosition: false }); this.assertNoDeviceFaults(); this.checkAction(epoch);
      const initial = this.samples.map(s => rawAngle(s.position, DEFAULT_DIRECTIONS[s.id-1]));
      try { targetPositions(initial); }
      catch (error) { throw new Error(`当前姿态超出软件限位：${error.message}；请支撑并断电调整，未发送目标`); }
      const initialPosition = await this.kinematics.calculate(initial, { hardware: true });
      this.checkAction(epoch);
      const solution = await this.kinematics.inverse(target, initial, true, { hardware: true, continuous });
      this.checkAction(epoch);
      if (!solution.success) throw new Error(`逆解未达到目标，最好误差 ${Number(solution.error).toFixed(2)} mm，未发送运动指令`);
      const positions = targetPositions(solution.angles_deg);
      const quantizedAngles = positions.map((p,i) => rawAngle(p, DEFAULT_DIRECTIONS[i]));
      const predicted = await this.kinematics.calculate(quantizedAngles, { hardware: true });
      this.checkAction(epoch);
      const error = Math.hypot(...target.map((v,i) => v-predicted.xyz_mm[i]));
      if (!Number.isFinite(error) || error > 2) throw new Error('编码器量化后的目标误差超过2mm，未发送运动指令');
      this.cartesianTarget = [...target]; this.planning = false;
      const distance = Math.hypot(...target.map((v,i) => v-initialPosition.xyz_mm[i]));
      const deltas = quantizedAngles.map((q,i) => Math.abs(q-initial[i]));
      const duration = Math.max(.02, distance/speed_mm_s, Math.max(...deltas)/60);
      const speeds = deltas.map(delta => Math.max(.1, delta/duration));
      const state = await this.executePositions(positions, epoch, speeds);
      return { ...state, inverseResult: { predicted_xyz_mm: predicted.xyz_mm, error_mm: error, angles_deg: quantizedAngles } };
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
    return this.snapshot();
  }
}
