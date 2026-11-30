import policy from './hardwarePolicy.json' with { type: 'json' };

// This is an application limit for this assembly, not the servo's native travel.
export const JOINT_LIMITS = Object.freeze(policy.jointLimits.map(pair => Object.freeze(pair)));
export const DIRECTIONS = Object.freeze(policy.directions);
export const ZERO_OFFSETS_DEG = Object.freeze(policy.zeroOffsetsDeg);
export const STANDBY_ANGLES = Object.freeze(policy.standbyAngles);
export function assertTargetAngle(angle, index) {
  if (typeof angle !== 'number' || !Number.isFinite(angle)) throw new Error('请输入有效角度');
  const [min, max] = JOINT_LIMITS[index];
  if (angle < min || angle > max) throw new Error(`${index + 1}号目标超出软件限位 ${min}°～${max}°`);
}
export function alarmMessage(code) {
  const names = policy.alarmBits.filter(([mask]) => code & mask).map(([, name]) => name);
  const known = policy.alarmBits.reduce((bits, [mask]) => bits | mask, 0);
  if (code & ~known) names.push(`未知报警0x${(code & ~known).toString(16)}`);
  return names.join('、');
}
export function deviceFaults(samples = []) {
  return samples.flatMap(sample => {
    const code = (sample.status || 0) | (sample.packet_error || 0);
    return code ? [{ id: sample.id, code, message: `${sample.id}号${alarmMessage(code)}（报警码${code}）` }] : [];
  });
}
export function motionBlockReason(state, now = Date.now()) {
  const faults = state.deviceFaults || deviceFaults(state.samples);
  if (faults.length) return faults.map(f => f.message).join('；');
  if (state.updatedAt && now - state.updatedAt > 1000) return '位置反馈已过期，请检查连接；未发送新目标';
  return '';
}
