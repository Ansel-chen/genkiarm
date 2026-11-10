import { SERVO_WS_PATH, validateAngleCommand } from './servoProtocol.js';

export function setupServoWebSocketClient(angleControls, { readAngles, positionDisplay } = {}) {
  const status = document.getElementById('servoWebSocketStatus');
  const url = new URL(SERVO_WS_PATH, window.location.href);
  url.protocol = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
  url.searchParams.set('role', 'viewer');
  document.getElementById('servoWebSocketAddress').textContent = url.href.replace('?role=viewer', '');
  let socket;
  let retry;
  let stopped = false;
  let positionRequest;
  let lastAngles = '';
  let lastSent = -Infinity;
  let positionSequence = 0;
  let positionTimeout;

  function updatePosition(time = performance.now()) {
    if (!readAngles || socket?.readyState !== WebSocket.OPEN || positionRequest || time - lastSent < 100) return;
    const angles = readAngles();
    const signature = angles.map(value => value.toFixed(8)).join(',');
    if (signature === lastAngles) return;
    const id = `position-${++positionSequence}`;
    positionRequest = { id, signature };
    lastSent = time;
    socket.send(JSON.stringify({ type: 'get_position', id, angles }));
    positionTimeout = setTimeout(() => {
      positionRequest = undefined;
      lastSent = performance.now() + 1900;
      positionDisplay?.error('正解请求超时，正在重试。');
    }, 6000);
  }

  function connect() {
    status.textContent = 'WebSocket 正在连接…';
    socket = new WebSocket(url);
    socket.addEventListener('open', () => {
      status.textContent = 'WebSocket 已连接，等待 Python 发送角度。';
      lastAngles = '';
      lastSent = -Infinity;
      updatePosition();
    });
    socket.addEventListener('message', event => {
      let message;
      try {
        message = JSON.parse(event.data);
        if (message.type === 'position' || message.type === 'position_error') {
          if (message.id !== positionRequest?.id) return;
          clearTimeout(positionTimeout);
          if (message.type === 'position') {
            lastAngles = positionRequest.signature;
            positionDisplay?.apply(message);
          } else {
            lastSent = performance.now() + 1900;
            positionDisplay?.error(message.message);
          }
          positionRequest = undefined;
          updatePosition();
          return;
        }
        if (message.type !== 'set_angles') return;
        const command = validateAngleCommand(message);
        angleControls.applyAngles(command.angles, { smooth: command.smooth });
        updatePosition();
        status.textContent = command.smooth ? '已接收 Python 角度（平滑运动模式）。' : '已应用 Python 发送的六个角度。';
        socket.send(JSON.stringify({ type: 'apply_result', request_id: message.request_id, ok: true }));
      } catch (error) {
        status.textContent = `WebSocket：${error.message}`;
        if (message?.request_id) socket.send(JSON.stringify({
          type: 'apply_result', request_id: message.request_id, ok: false, error: error.message,
        }));
      }
    });
    socket.addEventListener('error', () => { status.textContent = 'WebSocket 连接异常，正在重试。'; });
    socket.addEventListener('close', () => {
      clearTimeout(positionTimeout);
      positionRequest = undefined;
      positionDisplay?.error('坐标连接已断开，正在重连。');
      if (stopped) return;
      status.textContent = 'WebSocket 已断开，2 秒后自动重连。';
      retry = setTimeout(connect, 2000);
    });
  }
  connect();
  const stop = () => { stopped = true; clearTimeout(retry); clearTimeout(positionTimeout); socket?.close(); };
  window.addEventListener('pagehide', stop, { once: true });
  if (import.meta.hot) import.meta.hot.dispose(stop);
  return { update: updatePosition };
}
