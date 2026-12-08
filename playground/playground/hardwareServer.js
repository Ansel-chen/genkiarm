import { spawn } from 'node:child_process';
import { randomUUID } from 'node:crypto';
import { createInterface } from 'node:readline';
import { accessSync, constants, existsSync, readFileSync, readdirSync } from 'node:fs';
import { homedir } from 'node:os';
import { join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { WebSocketServer, WebSocket } from 'ws';
import { HardwareController, jointAngle } from './hardwareController.js';
import { startTeleopRecorder } from './teleopRecorder.js';
import { createKinematicsService } from './kinematicsService.js';
import { createCameraPreview } from './cameraPreviewService.js';
import { createActInference } from './actInferenceService.js';
import { createPi05Inference } from './pi05InferenceService.js';

const motionOps = ['run', 'run_xyz', 'run_gamepad', 'standby'];
const pidOps = ['pid_read', 'pid_set', 'pid_restore'];
const changingOps = [...motionOps, 'pid_set', 'pid_restore'];
const localHost = /^(localhost|127\.0\.0\.1)(:\d+)?$/;
const TELEOP_HEARTBEAT_MS = 1200;
const TELEOP_TICK_BUDGET_MS = 250;
// Match LeRobot's default teleoperation rate for connected feedback as well.
const HARDWARE_TICK_MS = 1000 / 60;
const RECORDINGS_DIR = fileURLToPath(new URL('./teaching_recordings/', import.meta.url));
let actModelsCache = { at: 0, models: [] };
function availableActModels() {
  if (Date.now() - actModelsCache.at < 2000) return actModelsCache.models;
  const models = [];
  let dirs = [];
  try {
    dirs = readdirSync(RECORDINGS_DIR, { withFileTypes: true })
      .filter(entry => entry.isDirectory() && (entry.name.startsWith('act-') || entry.name.startsWith('pi05-')));
  } catch {}
  for (const dir of dirs) {
    const family = dir.name.startsWith('pi05-') ? 'pi05' : 'act';
    const root = join(RECORDINGS_DIR, dir.name, 'checkpoints');
    let checkpoints = [];
    try { checkpoints = readdirSync(root, { withFileTypes: true }).filter(entry => entry.isDirectory()); } catch { continue; }
    for (const checkpoint of checkpoints) {
      const path = join(root, checkpoint.name, 'pretrained_model');
      try {
        const config = JSON.parse(readFileSync(join(path, 'config.json'), 'utf8'));
        if (family === 'act') {
          if (config.type !== 'act' || !existsSync(join(path, 'model.safetensors'))) continue;
        } else {
          if (config.type !== 'pi05' || !existsSync(join(path, 'adapter_config.json')) ||
              !existsSync(join(path, 'adapter_model.safetensors'))) continue;
        }
        const id = `${dir.name}/checkpoints/${checkpoint.name}/pretrained_model`;
        const suffix = family === 'pi05' ? ' · π0.5' : '';
        models.push({ id, label: `${dir.name} · ${checkpoint.name} 步${suffix}`, path, family });
      } catch {}
    }
  }
  actModelsCache = { at: Date.now(), models };
  return models;
}

const quote = value => "'" + value.replaceAll("'", "'\\''") + "'";
function canOpenServoPortDirectly() {
  const directory = '/dev/serial/by-id';
  const paths = existsSync(directory)
    ? readdirSync(directory).filter(name => name.includes('USB_Single_Serial')).map(name => `${directory}/${name}`) : [];
  paths.push(...[process.env.GENKI_SERVO_PORT, process.env.GENKI_LEADER_PORT].filter(Boolean));
  try {
    for (const path of paths) if (existsSync(path)) accessSync(path, constants.R_OK | constants.W_OK);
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
export function attachHardwareServer(http, { ioFactory = createServoWorker, kinematicsFactory = createKinematicsService, recordingFactory, replayLoader, cameraPreviewFactory = createCameraPreview, teleopRecorderFactory = startTeleopRecorder, actInferenceFactory = createActInference, pi05InferenceFactory = createPi05Inference, pollMs = HARDWARE_TICK_MS } = {}) {
  const wss = new WebSocketServer({ noServer: true, maxPayload: 4096 });
  let io; let kinematics; let controller; let stopTask = null; let owner = null; let busy = false; let heartbeat = 0; let closed = false;
  let cameraPreview = null;
  let teleop = null;
  let actRun = null;
  let actWorker = null;
  let teleopRecording = null;
  let teleopRecordingResult = null;
  let leaderView = null;
  let readLeaderAfter = 0;
  const leaderObservers = new Set();
  const queue = [];
  let deliveredFaultGeneration = 0;
  const send = (socket, message) => { if (socket.readyState === WebSocket.OPEN) socket.send(JSON.stringify(message)); };
  const broadcast = () => {
    const state = controller?.snapshot() ?? { connected: false, running: false, samples: [], updatedAt: 0, error: null };
    if ((state.faultGeneration || 0) !== deliveredFaultGeneration) {
      deliveredFaultGeneration = state.faultGeneration;
      for (let i = queue.length-1; i >= 0; i--) if ([...motionOps,'pid_set'].includes(queue[i].message.op)) result(queue.splice(i,1)[0], false, '舵机报警，待执行操作已取消', null, true);
    }
    for (const client of wss.clients) {
      if (client.bufferedAmount > 128 * 1024) continue;
      send(client, { type: 'state', ...state, owned: client === owner, available: true,
      teleop: teleop && { phase: teleop.phase },
      actRun: actRun && { phase: actRun.phase, queued: actRun.actions.length, error: actRun.error, clip: actRun.clip },
      actWarm: !!actWorker && actWorker.socket === client,
      actReady: !!actWorker?.readyDone && actWorker.socket === client,
      actCamera: actWorker && actWorker.socket === client && actWorker.camera ? {
        fps: actWorker.camera.fps, frame: actWorker.frame, token: actWorker.token, ready: !!actWorker.preview,
      } : null,
      actModels: availableActModels().map(({ id, label, family }) => ({ id, label, family })),
      teleopRecording: client === owner && teleopRecording ? {
        phase: teleopRecording.phase, count: teleopRecording.count, fps: teleopRecording.recorder?.fps,
      } : null,
      teleopCamera: cameraPreview?.socket === client && cameraPreview.placement === 'teleop' ? {
        phase: cameraPreview.closing ? 'closing' : cameraPreview.phase, fps: cameraPreview.fps,
      } : null,
      teleopRecordingResult: client === owner ? teleopRecordingResult : null,
        leaderView: state.connected && leaderObservers.has(client) ? leaderView : null });
    }
  };
  const result = (job, ok, error, data, cancelled = false) => send(job.socket, { type: 'result', id: job.message.id, op: job.message.op, ok, cancelled, ...(error ? { error } : {}), ...(data ? { data } : {}) });
  function startStop() {
    if (stopTask) return stopTask;
    stopTask = controller.stop();
    void stopTask.finally(() => {
      stopTask = null;
      broadcast();
      void pump();
    }).catch(() => {});
    return stopTask;
  }
  function resetCameraReady(session) {
    session.phase = 'starting';
    session.fps = null;
    session.ready = new Promise(resolve => { session.resolveReady = resolve; });
  }
  function startCameras(socket, placement = 'preview') {
    if (actWorker) throw new Error('ACT 推理相机仍占用双摄，请先在 ACT 面板关闭推理资源');
    if (placement === 'preview' && teleopRecording) throw new Error('请先结束遥操作录制');
    if (cameraPreview) throw new Error('双路预览已打开或正在关闭');
    const session = { socket, placement, token: randomUUID(), frame: 0 };
    resetCameraReady(session);
    cameraPreview = session;
    try {
      session.worker = cameraPreviewFactory(update => {
        if (cameraPreview !== session || session.closing) return;
        const recording = teleopRecording?.camera === session ? teleopRecording : null;
        if (update.retry) {
          if (session.phase === 'ready') resetCameraReady(session);
          session.preview = null;
          if (recording?.phase === 'recording') void finishTeleopRecording('摄像头连接中断');
          send(socket, { type: 'camera-preview', placement: session.placement, retry: update.retry });
        } else if (update.frames) {
          session.phase = 'ready';
          session.fps = update.fps;
          session.resolveReady(true);
          if (recording?.phase === 'recording') {
            try { recording.recorder.addFrame(update); }
            catch (error) { void finishTeleopRecording(error.message); }
          }
          if (socket.bufferedAmount < 128 * 1024) {
            session.preview = {
              front: Buffer.from(update.frames.front, 'base64'),
              wrist: Buffer.from(update.frames.wrist, 'base64'),
            };
            send(socket, { type: 'camera-preview', placement: session.placement, fps: update.fps,
              liveFrame: ++session.frame, token: session.token });
          }
        }
      }, error => {
        if (cameraPreview !== session) return;
        session.error = error;
        send(socket, { type: 'camera-preview', placement: session.placement, error });
        if (teleopRecording?.camera === session && teleopRecording.phase === 'recording') {
          void finishTeleopRecording(error);
        }
        void closeCameras();
      });
    } catch (error) {
      cameraPreview = null;
      throw error;
    }
    return session;
  }
  function closeCameras() {
    const session = cameraPreview;
    if (!session) return Promise.resolve();
    session.resolveReady(false);
    session.closing ??= Promise.resolve().then(() => session.worker.close()).finally(() => {
      if (cameraPreview === session) {
        cameraPreview = null;
        send(session.socket, { type: 'camera-preview', placement: session.placement, closed: true });
        broadcast();
      }
    });
    return session.closing;
  }
  async function waitForRecordingCamera(session) {
    let timer;
    const ready = await Promise.race([session.ready, new Promise(resolve => {
      timer = setTimeout(() => resolve(false), 8500);
    })]);
    clearTimeout(timer);
    if (!ready || session.phase !== 'ready' || session.closing) {
      if (cameraPreview === session && !session.closing) await closeCameras();
      throw new Error(session.error || '未收到同步的双路画面');
    }
  }
  function teleopPageAlive(session) {
    return !closed && owner === session.socket && session.socket.readyState === WebSocket.OPEN &&
      Date.now() - heartbeat <= TELEOP_HEARTBEAT_MS;
  }
  function publishLeader(samples) {
    if (!Array.isArray(samples) || samples.length !== 6 ||
        samples.some((axis, i) => axis.id !== i + 7 || !Number.isInteger(axis.position) ||
          axis.position < 0 || axis.position > 4095)) throw new Error('主臂六轴反馈不完整');
    leaderView = { samples, updatedAt: Date.now() };
  }
  async function pollLeader(now) {
    if (!leaderObservers.size || now < readLeaderAfter) return;
    try {
      publishLeader(await io.call('leader_read'));
      readLeaderAfter = 0;
    } catch (error) {
      leaderView = { samples: [], updatedAt: 0, error: error.message };
      readLeaderAfter = Date.now() + 1000;
    }
  }
  async function startTeleop(socket, args, beforeActivate) {
    if (owner !== socket) throw new Error('请在连接执行臂的页面开始遥操作');
    if (teleop || actRun || stopTask ||
        controller.running || controller.planning || controller.stopWarning || queue.length) {
      throw new Error('请先结束当前操作，等执行臂停稳');
    }
    controller.assertNoDeviceFaults();
    const session = { socket, phase: 'starting', mayHaveMoved: false, inFlight: false };
    teleop = session;
    heartbeat = Date.now();
    broadcast();
    try {
      const data = await io.call('teleop_start', { signs: args.signs });
      if (session.closing || !teleopPageAlive(session)) throw new Error('遥操作启动已取消');
      publishLeader(data.leader);
      if (beforeActivate) await beforeActivate(session);
      if (session.closing || !teleopPageAlive(session)) throw new Error('遥操作启动已取消');
      session.phase = 'active';
      broadcast();
      return data;
    } catch (error) {
      await endTeleop(error.message);
      throw error;
    }
  }
  async function startTeleopRecording(socket, args) {
    if (!controller?.connected || owner !== socket) throw new Error('请先在本页连接机械臂');
    if (teleop && (teleop.socket !== socket || teleop.phase !== 'active')) {
      throw new Error('请等本页遥操作就绪后再录制');
    }
    if (teleopRecording) {
      throw new Error('请先结束当前遥操作录制');
    }
    if (cameraPreview && cameraPreview.socket !== socket) {
      throw new Error('另一页面正在使用双摄预览，请在那一页关闭预览');
    }
    const task = typeof args?.task === 'string' ? args.task.trim() : '';
    if (!task || task.length > 160) throw new Error('请输入 1–160 字的任务名称');
    if (teleop) return openTeleopRecording(teleop, task);
    await startTeleop(socket, args, session => openTeleopRecording(session, task));
  }
  async function openTeleopRecording(session, task) {
    const recording = { phase: 'starting', count: 0, session };
    teleopRecordingResult = null;
    teleopRecording = recording;
    recording.opened = Promise.resolve().then(async () => {
      if (cameraPreview?.closing) await cameraPreview.closing;
      if (cameraPreview && cameraPreview.socket !== session.socket) {
        throw new Error('另一页面正在使用双摄预览');
      }
      const camera = cameraPreview ?? startCameras(session.socket, 'teleop');
      recording.camera = camera;
      if (camera.placement !== 'teleop') {
        camera.placement = 'teleop';
        send(session.socket, { type: 'camera-preview', placement: 'preview', closed: true, moved: true });
      }
      await waitForRecordingCamera(camera);
      if (recording.closing || !teleopPageAlive(session)) throw new Error('遥操作录制启动已取消');
      return teleopRecorderFactory({ task, fps: camera.fps });
    });
    broadcast();
    try {
      recording.recorder = await recording.opened;
      if (recording.closing || !teleopPageAlive(recording.session)) throw new Error('遥操作录制启动已取消');
      recording.phase = 'recording';
      broadcast();
    } catch (error) {
      if (teleopRecording === recording) await finishTeleopRecording(error.message);
      throw error;
    }
  }
  function finishTeleopRecording(reason = '', options = {}) {
    const recording = teleopRecording;
    if (!recording) return Promise.resolve();
    if (recording.closing) return recording.closing;
    recording.phase = 'saving';
    recording.closing = recording.opened.then(recorder => recorder.finish(reason, options))
      .catch(error => ({ error: error.message })).then(result => {
        teleopRecordingResult = result;
        teleopRecording = null;
        broadcast();
        return result;
      });
    broadcast();
    return recording.closing;
  }
  function endTeleop(message) {
    const session = teleop;
    if (!session) return Promise.resolve();
    if (session.closing) return session.closing;
    const hold = session.inFlight || session.mayHaveMoved;
    session.phase = 'stopping';
    const recordingDone = finishTeleopRecording(message);
    session.closing = (async () => {
      try {
        if (hold) await controller.stop();
      } finally {
        await io.call('teleop_end');
      }
    })().then(() => recordingDone).catch(error => {
      message = `${message}。停止未完全确认：${error.message}`;
      controller.stopWarning = message;
      throw error;
    }).finally(() => {
      teleop = null;
      send(session.socket, { type: 'teleop-status', message });
      broadcast();
      void pump();
    });
    broadcast();
    return session.closing;
  }
  async function ensureActWorker(socket, checkpoint, family = 'act', task = 'u盘放入盒中') {
    if (actWorker && actWorker.checkpoint === checkpoint && actWorker.family === family && !actWorker.worker?.error) {
      actWorker.socket = socket;
      actWorker.task = task;
      actWorker.worker.setTask?.(task);
      return actWorker;
    }
    if (actWorker) await closeActWorker('切换推理模型');
    const state = {
      checkpoint, family, task, socket, worker: null, ready: null, readyDone: false,
      camera: null, preview: null, frame: 0, token: randomUUID(),
      session: null, error: null,
    };
    const factory = family === 'pi05' ? pi05InferenceFactory : actInferenceFactory;
    const worker = factory({
      checkpoint, task,
      onChunk: chunk => handleActChunk(state, chunk),
      onError: (message, options) => handleActError(state, message, options?.recoverable === true),
      onCamera: update => handleActCamera(state, update),
    });
    state.worker = worker;
    state.ready = worker.ready;
    actWorker = state;
    return state;
  }
  function handleActCamera(state, update) {
    if (actWorker !== state || !update?.front || !update?.wrist) return;
    state.camera = { fps: update.fps, timestampsMs: update.timestampsMs };
    state.preview = {
      front: Buffer.from(update.front, 'base64'),
      wrist: Buffer.from(update.wrist, 'base64'),
    };
    state.frame++;
  }
  function handleActChunk(state, chunk) {
    const session = state.session;
    if (!session || actRun !== session || session.closing) return;
    const timestamp = Date.now();
    if (chunk.fresh && (timestamp - chunk.frameAt > 500 || timestamp - chunk.stateAt > 500)) {
      session.busy = false;
      send(session.socket, { type: 'act-run', phase: 'waiting', message: '等待新相机画面和六轴反馈' });
      return;
    }
    if (!Array.isArray(chunk.actions) || !chunk.actions.length ||
        chunk.actions.some(action => !Array.isArray(action) || action.length !== 6 ||
          action.some(value => !Number.isFinite(value)))) {
      void stopActRun('ACT 返回无效动作块').catch(() => {});
      return;
    }
    session.actions = chunk.actions;
    session.busy = false;
    send(session.socket, { type: 'act-run', phase: 'running', queued: session.actions.length });
    broadcast();
  }
  function handleActError(state, message, recoverable) {
    state.error = message;
    const session = state.session;
    if (session && actRun === session) {
      session.error = message;
      void stopActRun(message).catch(() => {});
    }
    if (!recoverable) void closeActWorker('ACT 推理进程已退出').catch(() => {});
  }
  async function closeActWorker(reason = '') {
    const state = actWorker;
    if (!state) return;
    actWorker = null;
    state.session = null;
    try { await state.worker?.close(); } catch {}
    broadcast();
  }
  async function initializeActSession(state, session) {
    try {
      if (cameraPreview) await closeCameras();
      if (session.closing || actRun !== session) return;
      state.worker.updateState({
        updatedAt: controller.updatedAt,
        angles: controller.samples.map(sample => jointAngle(sample.position, sample.id - 1)),
      });
      const model = await state.ready;
      state.readyDone = true;
      if (session.closing || actRun !== session) return;
      session.phase = 'running';
      session.actionIntervalMs = 1000 / (Number.isFinite(model.actionFps) && model.actionFps > 0 ? model.actionFps : 25);
      session.nextActionAt = Date.now() + session.actionIntervalMs;
      session.model = { device: model.device, chunkSize: model.chunkSize, nActionSteps: model.nActionSteps, actionFps: model.actionFps };
      send(session.socket, { type: 'act-run', phase: 'running', ...session.model });
      broadcast();
    } catch (error) {
      if (session.closing || actRun !== session) return;
      session.error = error.message;
      void stopActRun(error.message).catch(() => {});
    }
  }
  async function startActRun(socket, args = {}) {
    if (!controller?.connected || owner !== socket) throw new Error('请先在本页连接机械臂');
    if (actRun || teleop || controller.running || controller.planning || stopTask || queue.length) {
      throw new Error('请先停止其他操作，再启动 ACT');
    }
    controller.assertNoDeviceFaults();
    if (cameraPreview && cameraPreview.socket !== socket) throw new Error('请先在另一页面关闭双摄预览');
    const choices = availableActModels();
    const selected = args.model || choices.find(model => model.id === 'act-teleop-5000/checkpoints/005000/pretrained_model')?.id || choices[0]?.id;
    const choice = choices.find(model => model.id === selected);
    if (!choice) throw new Error('没有可运行的本地模型，请先完成训练');
    const checkpoint = choice.path;
    const family = choice.family || 'act';
    if (family === 'pi05') {
      if (!existsSync(join(checkpoint, 'adapter_config.json')) ||
          !existsSync(join(checkpoint, 'adapter_model.safetensors'))) {
        throw new Error('找不到所选 pi0.5 checkpoint 的 LoRA adapter');
      }
    } else if (!existsSync(join(checkpoint, 'model.safetensors'))) {
      throw new Error('找不到所选 ACT checkpoint 的 model.safetensors');
    }
    const task = family === 'pi05'
      ? (typeof args.task === 'string' && args.task.trim() ? args.task.trim() : 'u盘放入盒中')
      : null;
    const state = await ensureActWorker(socket, checkpoint, family, task || 'u盘放入盒中');
    const session = { socket, family, task, phase: 'starting', actions: [], busy: false, dispatched: false, error: null, clip: null, worker: state.worker };
    state.session = session;
    if (typeof state.worker.reset === 'function' && !state.worker.reset()) {
      await closeActWorker('ACT 推理进程已退出');
      throw new Error('ACT 推理进程已退出，请重新开始');
    }
    actRun = session;
    broadcast();
    void initializeActSession(state, session);
    return { phase: 'starting', model: selected, family, warm: state.readyDone };
  }
  async function stopActRun(reason = 'ACT 推理已停止') {
    const session = actRun;
    if (!session) return;
    if (session.closing) return session.closing;
    session.phase = 'stopping';
    session.error = reason === 'ACT 推理已停止' ? null : reason;
    session.closing = (async () => {
      let stopError;
      try { if (session.dispatched && controller?.connected) await controller.stop(); }
      catch (error) { stopError = error; controller.stopWarning = `停止未完全确认：${error.message}`; }
      try { actWorker?.worker.reset?.(); } catch {}
      try {
        actRun = null;
        if (actWorker?.session === session) actWorker.session = null;
      } finally {
        if (session.socket.readyState === WebSocket.OPEN) send(session.socket, { type: 'act-run', phase: 'stopped', message: stopError?.message || reason });
        broadcast();
      }
      if (stopError) throw stopError;
    })();
    broadcast();
    return session.closing;
  }
  function updateActState() {
    if (!actRun?.worker || !actWorker || !controller?.connected) return;
    if (controller.deviceFaults.length) {
      actRun.error = controller.deviceFaults.map(fault => fault.message).join('；');
      void stopActRun(actRun.error).catch(() => {});
      return;
    }
    actRun.worker.updateState({
      updatedAt: controller.updatedAt,
      angles: controller.samples.map(sample => jointAngle(sample.position, sample.id - 1)),
    });
  }
  async function tickActRun(session) {
    if (session.closing || session.phase !== 'running') return;
    if (session.actions.length) {
      const now = Date.now();
      if (now < session.nextActionAt) return;
      if (!controller.updatedAt || now - controller.updatedAt > 250) throw new Error('六轴反馈过期，ACT 推理已停止');
      const action = session.actions.shift();
      await controller.runActTarget(action);
      session.clip = controller.lastActClip;
      session.nextActionAt = now + session.actionIntervalMs;
      session.dispatched = true;
      return;
    }
    await controller.poll({ calculatePosition: false });
    controller.assertNoDeviceFaults();
    updateActState();
    if (!session.busy && actWorker?.camera) {
      session.busy = true;
      session.worker.requestChunk();
    }
  }
  async function tickTeleop(session, now) {
    session.inFlight = true;
    // If the worker call fails, a write may have occurred. Leave inFlight set for Stop.
    const frame = await io.call('teleop_tick', {
      deadline_ms: Math.min(now + TELEOP_TICK_BUDGET_MS, heartbeat + TELEOP_HEARTBEAT_MS),
    });
    publishLeader(frame.leader);
    session.inFlight = false;
    if (frame.positions) {
      session.mayHaveMoved = true;
      session.lastAction = frame.positions.map(jointAngle);
      if (!session.closing) {
        controller.targets = frame.positions;
        controller.running = true;
      }
    }
    if (!session.closing) {
      await controller.poll({ calculatePosition: false, feedback: frame.follower });
      controller.assertNoDeviceFaults();
      const recording = teleopRecording;
      if (recording?.session === session && recording.phase === 'recording') {
        try {
          if (recording.recorder.error) throw new Error(recording.recorder.error);
          if (session.lastAction) {
            recording.count = recording.recorder.add(controller.updatedAt, controller.samples,
              controller.samples.map(sample => jointAngle(sample.position, sample.id - 1)), session.lastAction);
          }
        } catch (error) {
          void finishTeleopRecording(error.message);
        }
      }
    }
  }
  async function pump() {
    if (busy || stopTask || closed || !queue.length) return;
    const job = queue.shift();
    const { socket, message } = job;
    busy = true;
    try {
      if (socket.readyState !== WebSocket.OPEN) throw new Error('操作页面已断开');
      if (actRun) throw new Error('ACT 推理运行中，请先停止');
      if (message.op === 'connect') {
        if (actWorker && actWorker.socket !== socket) await closeActWorker('控制页面已切换，ACT 推理资源已释放');
        if (!io) {
          io = serializeServoIo(ioFactory());
          kinematics = kinematicsFactory();
          controller = new HardwareController(io, () => Date.now(), kinematics);
        }
        owner = socket;
        heartbeat = Date.now();
      } else if (!controller?.connected) {
        throw new Error('请先连接机械臂');
      }
      if (message.op !== 'connect') {
        if ([...motionOps, 'pid_set'].includes(message.op)) controller.assertNoDeviceFaults();
        if (['pid_set', 'pid_restore'].includes(message.op) &&
            (controller.running || controller.planning)) {
          throw new Error('请先点击停止，再修改或恢复 PID');
        }
      }
      if ([...changingOps, 'stop'].includes(message.op)) {
        owner = socket;
        heartbeat = Date.now();
      }
      let data;
      if (message.op !== 'connect' || !controller.connected) {
        data = await controller[message.op](message.args || {});
      }
      if (message.op === 'disconnect') {
        if (cameraPreview?.socket === owner && cameraPreview.placement === 'teleop') await closeCameras();
        await closeActWorker('机械臂已断开，ACT 推理资源已释放');
        owner = null;
        leaderView = null;
        readLeaderAfter = 0;
      }
      result(job, true, null, data);
    } catch (error) {
      if (message.op === 'connect' && !controller?.connected) {
        owner = null;
        io?.close();
        kinematics?.close();
        io = kinematics = controller = null;
      }
      result(job, false, error.message, null, error.cancelled === true);
    } finally {
      busy = false;
      broadcast();
      void pump();
    }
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
        if (message.op === 'heartbeat') {
          if (owner === socket) heartbeat = Date.now();
          if (message.observeLeader === true) leaderObservers.add(socket);
          else leaderObservers.delete(socket);
          if (!leaderObservers.size && !teleop) { leaderView = null; readLeaderAfter = 0; }
          return;
        }
        if (message.op === 'profile') {
          // Read-only servo speed/acceleration diagnostics; never starts motion.
          if (!controller?.connected) throw new Error('请先连接机械臂');
          const job = { socket, message };
          void io.call('profile').then(data => result(job, true, null, data), error => result(job, false, error.message));
          return;
        }
        if (message.op === 'camera_preview_start' || message.op === 'camera_preview_stop') {
          const job = { socket, message };
          if (message.op === 'camera_preview_start') {
            startCameras(socket);
            result(job, true);
          } else {
            if (cameraPreview && cameraPreview.socket !== socket) throw new Error('请在打开预览的页面关闭摄像头');
            if (teleopRecording) throw new Error('请先结束本段录制，再关闭相机');
            void closeCameras().then(() => result(job, true), error => result(job, false, error.message));
          }
          return;
        }
        if (message.op === 'teleop_stop' || (message.op === 'stop' && teleop)) {
          if (message.op === 'teleop_stop' && teleop && teleop.socket !== socket) throw new Error('请在遥操作页面停止');
          const job = { socket, message };
          void endTeleop('遥操作已停止').then(() => result(job, true), error => result(job, false, error.message));
          return;
        }
        if(message.op==='act_start' || message.op==='act_stop' || message.op==='act_release') {
          const job={socket,message};
          if(message.op==='act_start')void startActRun(socket,message.args||{}).then(data=>result(job,true,null,data),error=>result(job,false,error.message));
          else if(actRun && actRun.socket!==socket)throw new Error('请在启动 ACT 的页面停止');
          else if(message.op==='act_release'){
            if(actWorker && actWorker.socket!==socket)throw new Error('请在启动 ACT 的页面释放推理资源');
            void (async()=>{if(actRun)await stopActRun('ACT 推理已停止');await closeActWorker('ACT 推理资源已释放');})().then(()=>result(job,true),error=>result(job,false,error.message));
          } else void stopActRun('ACT 推理已停止').then(()=>result(job,true),error=>result(job,false,error.message));
          return;
        }
        if(message.op==='teleop_start') {
          const job={socket,message};
          void startTeleop(socket,message.args||{}).then(data=>result(job,true,null,data),error=>result(job,false,error.message));
          return;
        }
        if(actRun)throw new Error('ACT 推理运行中，请先停止');
        if (['teleop_record_start', 'teleop_record_save', 'teleop_record_discard'].includes(message.op)) {
          if (message.op !== 'teleop_record_start' && teleop?.socket !== socket) {
            throw new Error('请在开启遥操作的页面录制');
          }
          const job = { socket, message };
          const operation = message.op === 'teleop_record_start' ? startTeleopRecording(socket, message.args) :
            finishTeleopRecording('', { discarded: message.op === 'teleop_record_discard' });
          void operation.then(data => result(job, true, null, data), error => result(job, false, error.message));
          return;
        }
        if (actRun) throw new Error('ACT 推理运行中，请先停止');
        if (!['connect', 'disconnect', ...motionOps, ...pidOps, 'stop'].includes(message.op)) throw new Error('不支持的操作');
        if (message.op !== 'connect' && !controller?.connected) throw new Error('请先连接机械臂');
        if ([...motionOps,'pid_set'].includes(message.op)) controller.assertNoDeviceFaults();
        if (['pid_set','pid_restore'].includes(message.op) && (controller.running || controller.planning)) throw new Error('请先点击停止，再修改或恢复PID');
        const job = { socket, message };
        if (['connect', 'disconnect', 'stop', ...changingOps].includes(message.op)) {
        }
        if (message.op === 'stop') {
          controller.cancelPlans();
          for (let i = queue.length-1; i>=0; i--) {
            if (changingOps.includes(queue[i].message.op)) result(queue.splice(i,1)[0],false,'操作已被停止取消',null,true);
          }
          owner = socket;
          heartbeat = Date.now();
          // IK runs outside the serial lane: Stop need not wait for it to finish.
          void startStop().then(data => result(job,true,null,data), error => result(job,false,error.message));
          return;
        } else {
          if (message.op === 'standby') {
            controller.cancelPlans();
            for (let i = queue.length-1; i >= 0; i--) if (changingOps.includes(queue[i].message.op)) result(queue.splice(i,1)[0],false,'旧操作已被返回待机姿势取消',null,true);
          } else if (['pid_set','pid_restore'].includes(message.op)) {
            controller.cancelPlans();
            for (let i = queue.length-1; i >= 0; i--) if (changingOps.includes(queue[i].message.op)) result(queue.splice(i,1)[0],false,'旧操作已被PID调参取消',null,true);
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
    socket.on('close', () => {
      leaderObservers.delete(socket);
      if (!leaderObservers.size && !teleop) { leaderView = null; readLeaderAfter = 0; }
      if (owner === socket) heartbeat = 0;
      if (cameraPreview?.socket === socket) void closeCameras();
      if (teleop?.socket === socket) void endTeleop('页面已断开，遥操作已停止').catch(() => {});
      if (actRun?.socket === socket) void stopActRun('页面已断开，ACT 推理已停止').catch(() => {});
      if (actWorker?.socket === socket) void (async () => {
        if (actRun?.socket === socket) await stopActRun('页面已断开，ACT 推理已停止').catch(() => {});
        await closeActWorker('页面已断开，ACT 推理资源已释放').catch(() => {});
      })();
    });
  });
  async function pollHardware() {
    const now = Date.now();
    if (teleop && !teleopPageAlive(teleop)) void endTeleop('页面通信中断，遥操作已停止').catch(() => {});
    if (busy || stopTask || queue.length || !controller?.connected || closed || teleop?.closing || actRun?.closing) return;
    busy = true;
    try {
      if (actRun) {
        if(actRun.phase==='running') await tickActRun(actRun);
        else {
          await controller.poll({calculatePosition:false});
          updateActState();
        }
      } else if (teleop?.phase === 'active') {
        await tickTeleop(teleop, now);
      } else if (owner && (owner.readyState !== WebSocket.OPEN || Date.now() - heartbeat > 3000)) {
        await controller.stop();
        await controller.disconnect(); owner = null;
        leaderView = null; readLeaderAfter = 0;
      } else {
        await controller.poll();
        updateActState();
        if (!stopTask && !queue.length) await pollLeader(now);
      }
    } catch (error) {
      controller.error = error.message;
      if (actRun)void stopActRun(`ACT中止：${error.message}`).catch(()=>{});
      else if (teleop) void endTeleop(`遥操作中止：${error.message}`).catch(() => {});
    }
    finally { busy = false; broadcast(); void pump(); }
  }
  let nextPoll = performance.now() + pollMs;
  let timer;
  function scheduleHardware() {
    timer = setTimeout(() => {
      const now = performance.now();
      // Advance to the next slot without queueing catch-up I/O.
      nextPoll += pollMs * Math.max(1, Math.floor((now - nextPoll) / pollMs) + 1);
      void pollHardware();
      if (!closed) scheduleHardware();
    }, Math.max(1, Math.ceil(nextPoll - performance.now())));
  }
  scheduleHardware();
  const close = () => {
    closed = true; clearTimeout(timer); http.off('upgrade', upgrade);
    const endingAct=(async()=>{
      if(actRun)await stopActRun('控制服务关闭，ACT 推理已停止');
      if(actWorker)await closeActWorker('控制服务关闭，ACT 推理资源已释放');
    })();
    void closeCameras();
    const endingTeleop = teleop && endTeleop('控制服务关闭，遥操作已停止');
    for (const client of wss.clients) client.terminate();
    controller?.cancelPlans();
    void Promise.all([endingAct, endingTeleop, stopTask].filter(Boolean)).finally(() => io?.close()).catch(() => {});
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
      const kind = params.get('kind');
      const jpeg = kind === 'act' ?
        (actWorker?.token === params.get('token') && actWorker.preview?.[view]) :
        kind === 'live' ?
        (cameraPreview?.token === params.get('token') && cameraPreview.preview?.[view]) :
        controller?.recording?.preview?.(view, params.get('frame'));
      if (!jpeg) { response.writeHead(404).end(); return; }
      response.writeHead(200, {'Content-Type':'image/jpeg','Content-Length':jpeg.length}).end(jpeg);
    } catch { response.writeHead(503).end(); }
  }
  return { close, teachingPreview };
}
