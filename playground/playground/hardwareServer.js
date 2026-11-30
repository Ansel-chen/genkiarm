import { spawn } from 'node:child_process';
import { createInterface } from 'node:readline';
import { accessSync, constants, existsSync, readdirSync } from 'node:fs';
import { homedir } from 'node:os';
import { fileURLToPath } from 'node:url';
import { WebSocketServer, WebSocket } from 'ws';
import { HardwareController } from './hardwareController.js';
import { createKinematicsService } from './kinematicsService.js';

const motionOps = ['run', 'run_xyz', 'standby', 'teach_replay'];
const teachingOps = ['teach_release', 'teach_start', 'teach_finish', 'teach_retry', 'teach_exit'];
const localHost = /^(localhost|127\.0\.0\.1)(:\d+)?$/;


const quote = value => "'" + value.replaceAll("'", "'\\''") + "'";
function canOpenServoPortDirectly() {
  const directory = '/dev/serial/by-id';
  const configured = process.env.GENKI_SERVO_PORT;
  const paths = configured ? [configured] : existsSync(directory)
    ? readdirSync(directory).filter(name => name.includes('USB_Single_Serial')).map(name => `${directory}/${name}`) : [];
  // Let the worker report absent or ambiguous devices itself.
  if (paths.length !== 1 || !existsSync(paths[0])) return true;
  try {
    accessSync(paths[0], constants.R_OK | constants.W_OK);
    return true;
  } catch { return false; }
}
export function createServoWorker() {
  const bundled = `${homedir()}/anaconda3/envs/arm-servo/bin/python`;
  const python = process.env.GENKI_SERVO_PYTHON || (existsSync(bundled) ? bundled : 'python3');
  const script = fileURLToPath(new URL('./python/servo_worker.py', import.meta.url));
  const direct = canOpenServoPortDirectly();
  const child = spawn(direct ? python : 'sg', direct ? ['-B', '-u', script] :
    ['dialout', '-c', `${quote(python)} -B -u ${quote(script)}`], { stdio: ['pipe', 'pipe', 'pipe'] });
  const pending = new Map(); let sequence = 0; let stderr = ''; let dead = null;
  child.stderr.on('data', chunk => { stderr = (stderr + chunk).slice(-3000); });
  const fail = error => { dead = error; for (const { reject, timer } of pending.values()) { clearTimeout(timer); reject(error); } pending.clear(); };
  child.on('error', fail);
  child.stdin.on('error', error => fail(new Error(`串口服务管道异常：${stderr.trim() || error.message}`)));
  child.on('close', () => fail(new Error(`串口服务已退出：${stderr.trim() || '检查 Python 环境、串口权限和官方 SDK 路径'}`)));
  createInterface({ input: child.stdout }).on('line', line => {
    let value; try { value = JSON.parse(line); } catch { return; }
    const request = pending.get(value.id); if (!request) return;
    clearTimeout(request.timer); pending.delete(value.id);
    if (value.ok) request.resolve(value.result);
    else { const error = new Error(value.error); if (typeof value.motion_uncertain === 'boolean') error.motionUncertain = value.motion_uncertain; request.reject(error); }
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
// The same serial lane is shared by polling, Run and the fast Stop path.
export function serializeServoIo(raw) {
  let tail = Promise.resolve();
  return { call(op,args) { const work = tail.then(() => raw.call(op,args)); tail = work.catch(() => {}); return work; }, close() { void tail.finally(() => raw.close()); } };
}
export function attachHardwareServer(http, { ioFactory = createServoWorker, kinematicsFactory = createKinematicsService, recordingFactory, replayLoader, pollMs = 50 } = {}) {
  const wss = new WebSocketServer({ noServer: true, maxPayload: 4096 });
  let io; let kinematics; let controller; let stopTask = null; let owner = null; let busy = false; let heartbeat = 0; let closed = false;
  const queue = [];
  let deliveredFaultGeneration = 0;
  const send = (socket, message) => { if (socket.readyState === WebSocket.OPEN) socket.send(JSON.stringify(message)); };
  const broadcast = () => {
    const state = controller?.snapshot() ?? { connected: false, running: false, samples: [], updatedAt: 0, error: null };
    if ((state.faultGeneration || 0) !== deliveredFaultGeneration) {
      deliveredFaultGeneration = state.faultGeneration;
      for (let i = queue.length-1; i >= 0; i--) if (motionOps.includes(queue[i].message.op)) result(queue.splice(i,1)[0], false, '舵机报警，待执行目标已取消', null, true);
    }
    for (const client of wss.clients) send(client, { type: 'state', ...state, owned: client === owner, available: true });
  };
  const result = (job, ok, error, data, cancelled = false) => send(job.socket, { type: 'result', id: job.message.id, op: job.message.op, ok, cancelled, ...(error ? { error } : {}), ...(data ? { data } : {}) });
  async function pump() {
    if (busy || stopTask || closed || !queue.length) return;
    const job = queue.shift(); const { socket, message } = job; busy = true;
    try {
      if (socket.readyState !== WebSocket.OPEN) throw new Error('操作页面已断开');
      if (controller?.replay?.active && message.op !== 'disconnect') throw new Error('请先停止示教回放');
      if (message.op === 'connect') {
        if (controller?.teaching && owner !== socket) throw new Error('示教期间请使用原控制页面');
        if (!io) { io = serializeServoIo(ioFactory()); kinematics = kinematicsFactory(); controller = new HardwareController(io, () => Date.now(), kinematics, recordingFactory, replayLoader); }
        owner = socket; heartbeat = Date.now();
      } else if (!controller?.connected) throw new Error('请先连接机械臂');
      if (controller.teaching && message.op !== 'teach_replay' && motionOps.includes(message.op)) throw new Error('请先退出示教模式');
      if ([...motionOps,'stop'].includes(message.op)) { owner = socket; heartbeat = Date.now(); }
      let data;
      if (message.op === 'teach_replay') {
        data = await controller.teach_replay(() => !closed && owner === socket &&
          socket.readyState === WebSocket.OPEN && Date.now() - heartbeat <= 3000);
      } else if (message.op !== 'connect' || !controller.connected) data = await controller[message.op](message.args || {});
      if (message.op === 'disconnect') owner = null;
      result(job, true, null, data);
    } catch (error) {
      if (message.op === 'connect' && !controller?.connected) {
        owner = null;
        io?.close();
        kinematics?.close();
        io = kinematics = controller = null;
      }
      result(job, false, error.message, null, error.cancelled === true);
    } finally { busy = false; broadcast(); void pump(); }
  }
  const upgrade = (request, socket, head) => {
    if (new URL(request.url, 'http://localhost').pathname !== '/hardware-ws') return;
    const host = request.headers.host;
    if (!localHost.test(host || '') || request.headers.origin !== `http://${host}`) {
      socket.write('HTTP/1.1 403 Forbidden\r\nConnection: close\r\n\r\n'); socket.destroy(); return;
    }
    wss.handleUpgrade(request, socket, head, client => wss.emit('connection', client));
  };
  http.on('upgrade', upgrade);
  wss.on('connection', socket => {
    broadcast(); socket.on('error', () => {});
    socket.on('message', raw => {
      let message;
      try {
        message = JSON.parse(raw.toString());
        if (message.op === 'heartbeat') { if (owner === socket) heartbeat = Date.now(); return; }
        if (!['connect', 'disconnect', ...motionOps, ...teachingOps, 'stop'].includes(message.op)) throw new Error('不支持的操作');
        if (message.op !== 'connect' && !controller?.connected) throw new Error('请先连接机械臂');
        if ((teachingOps.includes(message.op) || message.op === 'teach_replay') && owner !== socket) throw new Error('请在连接机械臂的页面操作示教');
        if (controller?.replay?.active && !['stop','disconnect'].includes(message.op)) throw new Error('请先停止示教回放');
        if (controller?.teaching && message.op !== 'teach_replay' && motionOps.includes(message.op)) throw new Error('请先退出示教模式');
        if (motionOps.includes(message.op)) controller.assertNoDeviceFaults();
        const job = { socket, message };
        if (message.op === 'stop') {
          controller.cancelPlans();
          for (let i = queue.length-1; i>=0; i--) {
            if (motionOps.includes(queue[i].message.op) || ['teach_start','teach_release'].includes(queue[i].message.op)) result(queue.splice(i,1)[0],false,'运行已被停止取消',null,true);
          }
          if (!controller.teaching) owner = socket;
          heartbeat = Date.now();
          // IK runs outside the serial lane: Stop need not wait for it to finish.
          if (stopTask) { void stopTask.then(() => result(job,true), error => result(job,false,error.message)); return; }
          stopTask = controller.stop();
          void stopTask.then(data => result(job,true,null,data), error => result(job,false,error.message))
            .finally(() => { stopTask=null; broadcast(); void pump(); });
          return;
        } else {
          if (message.op === 'standby') {
            controller.cancelPlans();
            for (let i = queue.length-1; i >= 0; i--) if (motionOps.includes(queue[i].message.op)) result(queue.splice(i,1)[0],false,'旧目标已被返回待机姿势取消',null,true);
          } else if (motionOps.includes(message.op) && controller?.planning) controller.cancelPlans();
          if (message.op === 'run_xyz' && message.args?.continuous) {
            for (let i=queue.length-1;i>=0;i--) if (queue[i].message.op === 'run_xyz' && queue[i].message.args?.continuous) result(queue.splice(i,1)[0],false,'拖动目标已更新',null,true);
          }
          if (queue.length >= 4) throw new Error('上一操作仍在处理');
          if (message.op === 'standby') queue.unshift(job); else queue.push(job);
        }
        void pump();
      } catch (error) { send(socket, { type: 'result', id: message?.id, ok: false, error: error.message }); }
    });
    socket.on('close', () => { if (owner === socket) heartbeat = 0; });
  });
  const timer = setInterval(async () => {
    if (busy || stopTask || queue.length || !controller?.connected || closed) return;
    busy = true;
    try {
      if (owner && (owner.readyState !== WebSocket.OPEN || Date.now() - heartbeat > 3000)) {
        if (!controller.teaching) await controller.stop();
        await controller.disconnect(); owner = null;
      } else if (!controller.replay?.active) await controller.poll();
    } catch (error) { controller.error = error.message; }
    finally { busy = false; broadcast(); void pump(); }
  }, pollMs);
  const close = () => {
    closed = true; clearInterval(timer); http.off('upgrade', upgrade);
    for (const client of wss.clients) client.terminate();
    if (controller?.recording) void controller.finishTeaching('控制服务关闭').catch(console.error);
    if (controller?.replay?.active && !stopTask) stopTask = controller.stop();
    controller?.cancelPlans();
    if (stopTask) void stopTask.finally(() => io?.close()).catch(() => {});
    else io?.close();
    kinematics?.close(); wss.close();

  };
  http.once('close', close);
  function teachingPreview(request, response) {
    response.setHeader('Cache-Control','no-store');
    response.setHeader('Cross-Origin-Resource-Policy','same-origin');
    if (request.method !== 'GET' || !localHost.test(request.headers.host || '') ||
        ['cross-site','same-site'].includes(request.headers['sec-fetch-site'])) {
      response.writeHead(403).end();
      return;
    }
    try {
      const params = new URL(request.url, 'http://localhost').searchParams;
      const view = params.get('view') ?? 'front';
      if (view !== 'front' && view !== 'wrist') { response.writeHead(404).end(); return; }
      const jpeg = controller?.recording?.preview?.(view, params.get('frame'));
      if (!jpeg) { response.writeHead(404).end(); return; }
      response.writeHead(200, {'Content-Type':'image/jpeg','Content-Length':jpeg.length}).end(jpeg);
    } catch { response.writeHead(503).end(); }
  }
  return { close, teachingPreview };
}
