// Hardware policy lives on the server as well as the UI; no client can bypass it.
export const COUNTS_PER_DEGREE = 4096 / 360;
// Confirmed by the user while manually moving this assembled arm.
export const DEFAULT_DIRECTIONS = Object.freeze([-1, -1, -1, -1, -1, 1]);
export const JOINT_NAMES = ['底座旋转', '大臂抬升', '小臂弯曲', '手腕俯仰', '手腕旋转', '夹爪开合'];
export function rawAngle(raw, direction = 1) {
  if (!Number.isInteger(raw) || raw < 0 || raw > 4095) throw new Error('位置原始值无效');
  return ((raw - 2048) / COUNTS_PER_DEGREE * direction) || 0;
}
export function angleRaw(angle, direction) {
  const raw = Math.round(2048 + angle * COUNTS_PER_DEGREE * direction);
  if (!Number.isFinite(angle) || raw < 0 || raw > 4095) throw new Error('目标超出编码器范围，禁止绕圈');
  return raw;
}
export class HardwareController {
  constructor(io, now = () => Date.now()) {
    this.io = io; this.now = now; this.connected = false; this.armed = null;
    this.maps = Array.from({ length: 6 }, () => ({ direction: null, min: null, max: null, verified: false }));
    this.samples = []; this.updatedAt = 0; this.error = null; this.needsStop = false;
    this.readDurationMs = 0; this.sampleIntervalMs = 0; this.readErrorCount = 0; this.lastReadFault = null;
  }
  joint(id) { if (!Number.isInteger(id) || id < 1 || id > 6) throw new Error('关节编号应为1～6'); return this.maps[id - 1]; }
  snapshot() {
    return { connected: this.connected, armed: this.armed?.id ?? null, maps: this.maps,
      updatedAt: this.updatedAt, error: this.error, needsStop: this.needsStop,
      readErrorCount: this.readErrorCount, lastReadFault: this.lastReadFault,
      readDurationMs: this.readDurationMs, sampleHz: this.sampleIntervalMs > 0 ? 1000 / this.sampleIntervalMs : null,
      samples: this.samples.map(s => ({ ...s, angle: rawAngle(s.position, this.maps[s.id - 1].direction ?? DEFAULT_DIRECTIONS[s.id - 1]), directionVerified: this.maps[s.id - 1].direction !== null })) };
  }
  async connect() {
    if (this.connected) throw new Error('已经连接');
    await this.io.call('connect'); this.connected = true; this.readErrorCount = 0; this.lastReadFault = null;
    this.maps = this.maps.map(() => ({ direction: null, min: null, max: null, verified: false }));
    try { await this.poll(); } catch (error) { await this.io.call('disconnect').catch(() => {}); this.connected = false; throw error; }
    return this.snapshot();
  }
  async poll() {
    if (!this.connected) return this.snapshot();
    try {
      const started = performance.now();
      const data = await this.io.call('read');
      this.readDurationMs = performance.now() - started;
      if (!Array.isArray(data) || data.length !== 6 || new Set(data.map(x => x.id)).size !== 6) throw new Error('六个舵机反馈不完整');
      for (const s of data) {
        this.joint(s.id); rawAngle(s.position);
        if (s.status !== 0 || s.voltage < 6 || s.voltage > 7.4 || ![0, 1].includes(s.torque)) throw new Error(`${s.id}号状态或供电异常：电压${s.voltage}V，状态${s.status}，扭矩${s.torque}`);
      }
      const receivedAt = this.now();
      const interval = receivedAt - this.updatedAt;
      if (this.updatedAt && interval > 0) this.sampleIntervalMs = this.sampleIntervalMs ? .8 * this.sampleIntervalMs + .2 * interval : interval;
      this.samples = data; this.updatedAt = receivedAt; this.error = null;
      if (this.armed && data.find(s => s.id === this.armed.id).torque !== 1) throw new Error('选中关节已失去扭矩保持，请重新检查');
      return this.snapshot();
    } catch (error) { this.readErrorCount++; this.lastReadFault = { at: this.now(), error: error.message }; this.error = error.message; if (this.armed) this.needsStop = true; this.armed = null; throw error; }
  }
  fresh(id) {
    this.joint(id);
    if (!this.connected || this.error || this.now() - this.updatedAt > 750 || this.needsStop) throw new Error('反馈过期或存在故障，禁止控制');
    const sample = this.samples.find(s => s.id === id);
    if (!sample) throw new Error('缺少关节反馈');
    return sample;
  }
  configure({ id, direction, min, max, verified }) {
    const map = this.joint(id); this.fresh(id);
    if (this.armed) throw new Error('请先停止控制');
    if (![1, -1].includes(direction)) throw new Error('请先确认正角度对应的编码器方向');
    if (typeof verified !== 'boolean') throw new Error('行程确认状态无效');
    if (verified && (typeof min !== 'number' || typeof max !== 'number' || !Number.isFinite(min) || !Number.isFinite(max) || min >= max || min < (id === 6 ? 0 : -90) || max > 90 || (id === 6 && min !== 0))) throw new Error('行程必须在模型范围内，夹爪从0°开始');
    Object.assign(map, { direction, min: verified ? min : null, max: verified ? max : null, verified });
    return this.snapshot();
  }
  async arm({ id, supported }) {
    const map = this.joint(id);
    if (supported !== true) throw new Error('先支撑机械臂并确认活动空间');
    await this.poll(); const sample = this.fresh(id);
    if (this.armed) throw new Error('每次仅能启用一个关节');
    if (map.direction === null) throw new Error('请先应用关节正方向');
    if (this.samples.some(s => s.torque !== 0)) throw new Error('已有舵机开启扭矩，请支撑后明确关闭扭矩再试');
    const angle = rawAngle(sample.position, map.direction);
    if (map.verified && (angle < map.min || angle > map.max)) throw new Error('当前角度在确认行程之外');
    if (id === 6 && angle < 0) throw new Error('夹爪角度为负，请检查零位和张开方向');
    // From here on failure may mean the servo accepted a write but the reply was lost.
    this.needsStop = true;
    await this.io.call('arm', { id, position: sample.position });
    this.armed = { id, anchor: angle }; this.needsStop = false;
    await this.poll(); return this.snapshot();
  }
  async move({ id, angle, delta }) {
    const map = this.joint(id);
    if (this.armed?.id !== id) throw new Error('该关节未启用控制');
    await this.poll(); const sample = this.fresh(id);
    const current = rawAngle(sample.position, map.direction);
    if (delta !== undefined) {
      if (delta !== -.5 && delta !== .5) throw new Error('点动仅允许±0.5°');
      angle = current + delta;
    }
    if (typeof angle !== 'number' || !Number.isFinite(angle) || Math.abs(angle - current) > 1.001) throw new Error('每次目标变化最多1°');
    if (id === 6 && angle < 0) throw new Error('夹爪禁止负角度');
    if (map.verified && (angle < map.min || angle > map.max)) throw new Error('目标超出已确认行程');
    if (!map.verified && Math.abs(angle - this.armed.anchor) > 2) throw new Error('调试累计范围为启用位置±2°');
    // Bound the quantized command too, not just the floating-point UI request.
    const position = angleRaw(angle, map.direction); const actual = rawAngle(position, map.direction);
    if (map.verified && (actual < map.min || actual > map.max)) throw new Error('量化后目标超出行程');
    if (!map.verified && Math.abs(actual - this.armed.anchor) > 2) throw new Error('量化后目标超出调试范围±2°');
    if (id === 6 && actual < 0) throw new Error('夹爪禁止负角度');
    try { await this.io.call('move', { id, position }); await this.poll(); }
    catch (error) { this.needsStop = true; this.armed = null; throw error; }
    return this.snapshot();
  }
  async stop() {
    // Holding is only requested for the servo explicitly armed in this session.
    const id = this.armed?.id; this.armed = null;
    if (id) {
      this.needsStop = true;
      await this.io.call('hold', { id });
      this.needsStop = false;
    }
    await this.poll(); return this.snapshot();
  }
  async release({ supported }) {
    if (!this.connected || supported !== true) throw new Error('关闭扭矩前请支撑机械臂');
    this.armed = null; this.needsStop = true;
    await this.io.call('release'); this.needsStop = false;
    await this.poll(); return this.snapshot();
  }
  async disconnect() {
    if (this.armed) await this.stop();
    await this.io.call('disconnect'); this.connected = false; this.updatedAt = 0; this.samples = []; this.sampleIntervalMs = 0; this.readDurationMs = 0;
    this.maps = this.maps.map(() => ({ direction: null, min: null, max: null, verified: false }));
    return this.snapshot();
  }
}
