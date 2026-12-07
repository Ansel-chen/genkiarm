import { spawn } from 'node:child_process';
import { createInterface } from 'node:readline';
import { fileURLToPath } from 'node:url';

export function createCameraPreview(publish, onFailure, { testSource = false } = {}) {
  const script = fileURLToPath(new URL('./python/teaching_camera.py', import.meta.url));
  const child = spawn(process.env.GENKI_CAMERA_PYTHON || '/usr/bin/python3',
    ['-B', '-u', script, '--preview-pair', ...(testSource ? ['--test-source'] : [])],
    { stdio: ['ignore', 'pipe', 'pipe'] });
  const reader = createInterface({ input: child.stdout });
  let stderr = '';
  let stopping = false;
  let exited = false;
  let spawnError;
  child.stderr.on('data', chunk => { stderr = (stderr + chunk).slice(-2000); });
  child.on('error', error => { spawnError = error.message; });
  reader.on('line', line => {
    if (stopping) return;
    let pair;
    try { pair = JSON.parse(line); } catch { return; }
    if (Number.isInteger(pair.retry)) publish({ retry: pair.retry });
    else if (typeof pair.front === 'string' && typeof pair.wrist === 'string') {
      publish({ frames: { front: pair.front, wrist: pair.wrist }, fps: pair.fps, timestampsMs: pair.timestamps_ms });
    }
  });
  const closed = new Promise(resolve => child.once('close', code => {
    exited = true;
    reader.close();
    resolve();
    if (!stopping) onFailure(spawnError || stderr.trim().split('\n').at(-1) || `摄像头服务已退出 (${code})`);
  }));
  return {
    async close() {
      stopping = true;
      if (exited) return;
      child.kill('SIGTERM');
      const timer = setTimeout(() => child.kill('SIGKILL'), 1500);
      try { await closed; } finally { clearTimeout(timer); }
    },
  };
}
