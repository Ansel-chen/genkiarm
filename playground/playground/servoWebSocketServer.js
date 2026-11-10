import { randomUUID } from 'node:crypto';
import { WebSocket, WebSocketServer } from 'ws';
import { SERVO_WS_PATH, validateAngleCommand } from './servoProtocol.js';
import { createKinematicsService } from './kinematicsService.js';

// 与 Vite 共用 HTTP 端口，保留 Vite 自己的热更新 WebSocket。
export function attachServoWebSocketServer(httpServer, { acknowledgementTimeout = 5000 } = {}) {
  const server = new WebSocketServer({ noServer: true, maxPayload: 4096 });
  const viewers = new Set();
  const pending = new Map();
  const kinematics = createKinematicsService();
  let latestCommand;
  const send = (socket, message) => {
    if (socket.readyState === WebSocket.OPEN) socket.send(JSON.stringify(message));
  };

  function finish(requestId, result) {
    const request = pending.get(requestId);
    if (!request) return;
    clearTimeout(request.timer);
    pending.delete(requestId);
    send(request.sender, { ...result, ...(request.command.id === undefined ? {} : { id: request.command.id }) });
  }

  function upgrade(request, socket, head) {
    const url = new URL(request.url, 'http://localhost');
    if (url.pathname !== SERVO_WS_PATH) return;
    server.handleUpgrade(request, socket, head, client => {
      server.emit('connection', client, url.searchParams.get('role') === 'viewer');
    });
  }
  httpServer.on('upgrade', upgrade);

  server.on('connection', (socket, isViewer) => {
    socket.on('error', () => {}); // 单个客户端异常不影响其他连接。
    if (isViewer) viewers.add(socket);
    send(socket, { type: 'hello', role: isViewer ? 'viewer' : 'controller', viewers: viewers.size });
    if (isViewer && latestCommand) send(socket, latestCommand);

    socket.on('message', (data, isBinary) => {
      let message;
      try {
        if (isBinary) throw new Error('请发送 JSON 文本消息。');
        message = JSON.parse(data.toString());
        if (message?.type === 'solve_ik' || message?.type === 'plan_fixed_tip') {
          validateAngleCommand({ type: 'set_angles', angles: message.angles, id: message.id });
          const { id, angles } = message;
          let calculation;
          if (message.type === 'solve_ik') {
            const target = message.target_xyz_mm;
            if (!Array.isArray(target) || target.length !== 3 || target.some(v => typeof v !== 'number' || !Number.isFinite(v))) {
              throw new Error('目标 XYZ 必须是三个有限数字，单位 mm。');
            }
            if (message.keep_gripper !== undefined && typeof message.keep_gripper !== 'boolean') {
              throw new Error('keep_gripper 必须是布尔值。');
            }
            calculation = kinematics.inverse(target, angles, message.keep_gripper ?? true);
          } else {
            const motion = message.motion ?? 'arm';
            if (!['arm', 'orientation'].includes(motion)) throw new Error('未知固定点动作模式。');
            calculation = kinematics.fixedTip(angles, motion);
          }
          const type = message.type === 'solve_ik' ? 'ik_result' : 'fixed_tip_plan';
          calculation.then(result => send(socket, { ...result, type, id }))
            .catch(error => send(socket, { type: 'kinematics_error', id, message: error.message }));
          return;
        }
        if (message?.type === 'get_position') {
          // 复用输入校验，但保留原始角度精度，不能把运动中的角度取整到 0.1°。
          validateAngleCommand({ type: 'set_angles', angles: message.angles, id: message.id });
          const { id, angles } = message;
          kinematics.calculate(angles).then(result => send(socket, {
            type: 'position', id, angles, ...result, reference_frame: 'Base', unit: 'mm',
          })).catch(error => send(socket, { type: 'position_error', id, message: error.message }));
          return;
        }
        if (isViewer) {
          if (message?.type !== 'apply_result') throw new Error('浏览器连接仅接收角度并返回执行结果。');
          const request = pending.get(message.request_id);
          if (!request || !request.recipients.has(socket)) return;
          request.recipients.delete(socket);
          if (message.ok === true) {
            finish(message.request_id, {
              type: 'ack', status: request.command.smooth ? 'scheduled' : 'applied',
              angles: request.command.angles, smooth: request.command.smooth, viewers: request.viewerCount,
            });
          } else if (!request.recipients.size) {
            finish(message.request_id, { type: 'error', message: message.error || '浏览器无法执行角度。' });
          }
          return;
        }

        const command = validateAngleCommand(message);
        const requestId = randomUUID();
        latestCommand = { ...command, request_id: requestId };
        const recipients = new Set([...viewers].filter(viewer => viewer.readyState === WebSocket.OPEN));
        if (!recipients.size) {
          send(socket, { ...command, type: 'ack', status: 'queued', viewers: 0 });
          return;
        }
        const timer = setTimeout(() => finish(requestId, {
          type: 'error', message: '浏览器未在 5 秒内确认执行，请检查页面是否加载完成。',
        }), acknowledgementTimeout);
        pending.set(requestId, { sender: socket, command, recipients, viewerCount: recipients.size, timer });
        for (const viewer of recipients) send(viewer, latestCommand);
      } catch (error) {
        send(socket, { type: 'error', message: error.message,
          ...(typeof message?.id === 'string' ? { id: message.id } : {}) });
      }
    });

    socket.on('close', () => {
      viewers.delete(socket);
      for (const [id, request] of pending) {
        if (request.sender === socket) {
          clearTimeout(request.timer);
          pending.delete(id);
        } else if (request.recipients.delete(socket) && !request.recipients.size) {
          finish(id, { type: 'error', message: '浏览器已断开，未确认执行。' });
        }
      }
    });
  });

  let closed = false;
  const close = () => {
    if (closed) return;
    closed = true;
    httpServer.off('close', close);
    httpServer.off('upgrade', upgrade);
    for (const request of pending.values()) clearTimeout(request.timer);
    pending.clear();
    kinematics.close();
    for (const socket of server.clients) socket.terminate();
    server.close();
  };
  httpServer.once('close', close);
  return { close };
}
