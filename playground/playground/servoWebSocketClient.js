import { SERVO_WS_PATH, validateAngleCommand } from './servoProtocol.js';

export function setupServoWebSocketClient(angleControls) {
  const status = document.getElementById('servoWebSocketStatus');
  const url = new URL(SERVO_WS_PATH, window.location.href);
  url.protocol = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
  url.searchParams.set('role', 'viewer');
  document.getElementById('servoWebSocketAddress').textContent = url.href.replace('?role=viewer', '');
  let socket;
  let retry;
  let stopped = false;

  function connect() {
    status.textContent = 'WebSocket 正在连接…';
    socket = new WebSocket(url);
    socket.addEventListener('open', () => { status.textContent = 'WebSocket 已连接，等待 Python 发送角度。'; });
    socket.addEventListener('message', event => {
      let message;
      try {
        message = JSON.parse(event.data);
        if (message.type !== 'set_angles') return;
        const command = validateAngleCommand(message);
        angleControls.applyAngles(command.angles, { smooth: command.smooth });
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
      if (stopped) return;
      status.textContent = 'WebSocket 已断开，2 秒后自动重连。';
      retry = setTimeout(connect, 2000);
    });
  }
  connect();
  const stop = () => { stopped = true; clearTimeout(retry); socket?.close(); };
  window.addEventListener('pagehide', stop, { once: true });
  if (import.meta.hot) import.meta.hot.dispose(stop);
}
