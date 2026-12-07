import { spawn } from 'node:child_process';
import { createInterface } from 'node:readline';
import { fileURLToPath } from 'node:url';

export function createKinematicsService({ python = process.env.KINEMATICS_PYTHON || 'python3', timeoutMs = 5000 } = {}) {
  const script = fileURLToPath(new URL('./python/kinematics_worker.py', import.meta.url));
  const pending = new Map();
  let worker;
  let sequence = 0;
  let closed = false;
  let retryAfter = 0;
  let lastError;

  function fail(child, error) {
    if (worker !== child) return;
    worker = undefined;
    lastError = error;
    retryAfter = Date.now() + 2000;
    for (const request of pending.values()) {
      clearTimeout(request.timer);
      request.reject(error);
    }
    pending.clear();
    child.kill();
  }

  function start() {
    if (worker) return worker;
    if (Date.now() < retryAfter) throw lastError;
    const child = spawn(python, ['-u', script], { stdio: ['pipe', 'pipe', 'pipe'] });
    worker = child;
    let stderr = '';
    child.stderr.on('data', chunk => { stderr = (stderr + chunk).slice(-2000); });
    child.on('error', error => fail(child, new Error(`无法启动 Python 正解：${error.message}；可设置 KINEMATICS_PYTHON。`)));
    child.on('exit', () => fail(child, new Error(`Python 正解进程已退出，请检查 python/requirements.txt。${stderr.trim().split('\n').at(-1) || ''}`)));
    child.stdin.on('error', error => fail(child, error));
    const lines = createInterface({ input: child.stdout });
    lines.on('line', line => {
      try {
        const result = JSON.parse(line);
        const request = pending.get(result.id);
        if (!request) return;
        clearTimeout(request.timer);
        pending.delete(result.id);
        if (result.ok) request.resolve(result.data);
        else request.reject(new Error(result.error));
      } catch (error) {
        fail(child, new Error(`Python 运动学返回了无效结果：${error.message}`));
      }
    });
    return child;
  }

  function request(method, payload) {
    if (closed) return Promise.reject(new Error('运动学服务已关闭。'));
    if (pending.size >= 64) return Promise.reject(new Error('运动学服务忙，请稍后重试。'));
    return new Promise((resolve, reject) => {
      const child = start();
      const id = ++sequence;
      const timer = setTimeout(() => fail(child, new Error('Python 运动学计算超时，请检查 Python 环境。')), timeoutMs);
      pending.set(id, { resolve, reject, timer });
      child.stdin.write(`${JSON.stringify({ ...payload, id, method })}\n`, error => {
        if (error) fail(child, error);
      });
    });
  }

  return {
    calculate: (angles, { hardware = false } = {}) => request('position', { angles, hardware }),
    inverse: (target, angles, keepGripper = true, { hardware = false, continuous = false } = {}) => request('inverse', { target_xyz_mm: target, angles, keep_gripper: keepGripper, hardware, continuous }),
    gamepadStep: (angles, deltaMm, lineXyz) => request('gamepad_step', { angles, delta_mm: deltaMm, line_xyz_mm: lineXyz }),
    fixedTip: (angles, motion = 'arm') => request('fixed_tip', { angles, motion }),
    close() {
      closed = true;
      if (worker) fail(worker, new Error('正解服务已关闭。'));
    },
  };
}
