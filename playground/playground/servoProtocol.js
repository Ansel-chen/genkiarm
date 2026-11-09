export const SERVO_WS_PATH = '/servo-ws';

export function validateAngleCommand(message) {
  if (!message || message.type !== 'set_angles') throw new Error('消息类型必须是 set_angles。');
  if (!Array.isArray(message.angles) || message.angles.length !== 6) {
    throw new Error('angles 必须是按 1～6 号顺序排列的六个角度。');
  }
  if (message.angles.some(value => typeof value !== 'number' || !Number.isFinite(value) || value < -90 || value > 90)) {
    throw new Error('每个角度必须是 -90～90 之间的有限数字。');
  }
  if (message.smooth !== undefined && typeof message.smooth !== 'boolean') {
    throw new Error('smooth 必须是布尔值。');
  }
  if (message.id !== undefined && (typeof message.id !== 'string' || message.id.length > 128)) {
    throw new Error('id 必须是不超过 128 个字符的字符串。');
  }
  return {
    type: 'set_angles',
    angles: message.angles.map(value => Math.round(value * 10) / 10),
    smooth: message.smooth ?? false,
    ...(message.id === undefined ? {} : { id: message.id }),
  };
}
