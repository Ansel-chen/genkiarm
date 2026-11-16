import { spawn } from 'node:child_process';
import { createInterface } from 'node:readline';
import { existsSync } from 'node:fs';
import { homedir } from 'node:os';
import { fileURLToPath } from 'node:url';
import { WebSocketServer, WebSocket } from 'ws';
import { HardwareController } from './hardwareController.js';

const quote = value => "'" + value.replaceAll("'", "'\\''") + "'";
export function createServoWorker() {
  const bundled = `${homedir()}/anaconda3/envs/arm-servo/bin/python`;
  const python = process.env.GENKI_SERVO_PYTHON || (existsSync(bundled) ? bundled : 'python3');
  const script = fileURLToPath(new URL('./python/servo_worker.py', import.meta.url));
  const child = spawn('sg', ['dialout', '-c', `${quote(python)} -B -u ${quote(script)}`], { stdio: ['pipe', 'pipe', 'pipe'] });
  const pending = new Map(); let sequence = 0; let stderr = ''; let dead = null;
  child.stderr.on('data', chunk => { stderr = (stderr + chunk).slice(-3000); });
  const fail = error => { dead = error; for (const { reject, timer } of pending.values()) { clearTimeout(timer); reject(error); } pending.clear(); };
  child.on('error', fail);
  child.on('exit', () => fail(new Error(`串口服务已退出：${stderr || '检查Python环境、dialout权限和官方SDK路径'}`)));
  createInterface({ input: child.stdout }).on('line', line => {
    let value; try { value = JSON.parse(line); } catch { return; }
    const request = pending.get(value.id); if (!request) return;
    clearTimeout(request.timer); pending.delete(value.id);
    if (value.ok) request.resolve(value.result); else request.reject(new Error(value.error));
  });
  return {
    call(op, args = {}) {
      if (dead) return Promise.reject(dead);
      return new Promise((resolve, reject) => {
        const id = ++sequence;
        const timer = setTimeout(() => { pending.delete(id); reject(new Error('串口服务响应超时，结果不确定；停止操作并检查实物')); }, 4000);
        pending.set(id, { resolve, reject, timer });
        child.stdin.write(JSON.stringify({ id, op, args }) + '\n', error => { if (error) { clearTimeout(timer); pending.delete(id); reject(error); } });
      });
    },
    close() { child.stdin.end(); },
  };
}
export function attachHardwareServer(http, { ioFactory = createServoWorker, pollMs = 50 } = {}) {
  const wss = new WebSocketServer({ noServer: true, maxPayload: 4096 });
  let io; let controller; let owner = null; let busy = false; let commandWaiting = false; let heartbeat = 0; let closed = false;
  const send = (socket, message) => { if (socket.readyState === WebSocket.OPEN) socket.send(JSON.stringify(message)); };
  const broadcast = () => {
    const state = controller?.snapshot() ?? { connected: false, armed: null, maps: [], samples: [], updatedAt: 0, error: null };
    for (const client of wss.clients) send(client, { type: 'state', ...state, owned: client === owner, available: owner === null || client === owner });
  };
  const upgrade = (request, socket, head) => {
    if (new URL(request.url, 'http://localhost').pathname !== '/hardware-ws') return;
    const host = request.headers.host;
    // No cross-origin or remote-host access to physical actuators.
    if (!/^(localhost|127\.0\.0\.1)(:\d+)?$/.test(host || '') || request.headers.origin !== `http://${host}`) {
      socket.write('HTTP/1.1 403 Forbidden\r\nConnection: close\r\n\r\n'); socket.destroy(); return;
    }
    wss.handleUpgrade(request, socket, head, client => wss.emit('connection', client));
  };
  http.on('upgrade', upgrade);
  wss.on('connection', socket => {
    broadcast();
    socket.on('error', () => {});
    socket.on('message', async raw => {
      let message;
      try {
        message = JSON.parse(raw.toString());
        if (message.op === 'heartbeat') { if (owner === socket) heartbeat = Date.now(); return; }
        if (!['connect', 'disconnect', 'configure', 'arm', 'move', 'stop', 'release'].includes(message.op)) throw new Error('不支持的操作');
        if (commandWaiting) throw new Error('上一操作仍在等待，请稍后重试');
        if (owner && owner !== socket) throw new Error('另一网页正在使用机械臂');
        if (message.op !== 'connect' && owner !== socket) throw new Error('请先连接机械臂');
        // Let an in-flight read finish; reserve the next turn for the user command.
        // Faster telemetry must not starve stop/release or interleave SDK transactions.
        commandWaiting = true;
        try {
          const deadline = Date.now() + 4500;
          while (busy) {
            if (Date.now() >= deadline) throw new Error('串口操作等待超时，请检查实物');
            await new Promise(resolve => setTimeout(resolve, 2));
          }
          if (socket.readyState !== WebSocket.OPEN) throw new Error('操作页面已断开');
          if (owner && owner !== socket) throw new Error('另一网页正在使用机械臂');
          busy = true;
        } finally { commandWaiting = false; }
        try {
          if (message.op === 'connect') {
            if (controller?.connected) throw new Error('串口已连接');
            if (!io) { io = ioFactory(); controller = new HardwareController(io); }
            owner = socket; heartbeat = Date.now();
          }
          const fn = controller[message.op].bind(controller);
          await fn(message.args || {});
          if (message.op === 'disconnect') owner = null;
          send(socket, { type: 'result', id: message.id, ok: true });
        } finally { busy = false; broadcast(); }
      } catch (error) {
        if (message?.op === 'connect' && !controller?.connected) owner = null;
        send(socket, { type: 'result', id: message?.id, ok: false, error: error.message }); broadcast();
      }
    });
    socket.on('close', () => { if (owner === socket) heartbeat = 0; });
  });
  const timer = setInterval(async () => {
    if (busy || commandWaiting || !controller?.connected || closed) return;
    busy = true;
    try {
      if (owner && (owner.readyState !== WebSocket.OPEN || Date.now() - heartbeat > 3000)) {
        await controller.stop(); await controller.disconnect(); owner = null;
      } else await controller.poll();
    } catch (error) { controller.error = error.message; }
    finally { busy = false; broadcast(); }
  }, pollMs);
  const close = () => {
    closed = true; clearInterval(timer); http.off('upgrade', upgrade);
    for (const client of wss.clients) client.terminate();
    // No writes during a development reload or process shutdown.
    io?.close(); wss.close();
  };
  http.once('close', close);
  return { close };
}
