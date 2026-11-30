import { spawn } from 'node:child_process';
import { appendFileSync, mkdirSync, mkdtempSync, readFileSync, readdirSync, statSync, writeFileSync } from 'node:fs';
import { createInterface } from 'node:readline';
import { fileURLToPath } from 'node:url';
import { basename, join } from 'node:path';

const defaultRoot = fileURLToPath(new URL('./teaching_recordings/', import.meta.url));

export function loadLatestTeachingReplay(root = defaultRoot) {
  let directories;
  try { directories = readdirSync(root, {withFileTypes:true}); }
  catch (error) {
    if (error.code !== 'ENOENT') throw error;
    throw new Error('没有完整保存的示教片段');
  }
  let newest;
  for (const entry of directories) {
    if (!entry.isDirectory() || !entry.name.startsWith('episode-')) continue;
    const directory = join(root, entry.name);
    const metadataPath = join(directory, 'episode.json');
    const stat = statSync(metadataPath, {throwIfNoEntry:false});
    if (!stat?.isFile() || (newest && stat.mtimeMs <= newest.savedAt)) continue;
    let metadata;
    try { metadata = JSON.parse(readFileSync(metadataPath, 'utf8')); }
    catch (error) {
      if (error.code === 'ENOENT' || error instanceof SyntaxError) continue;
      throw error;
    }
    if (metadata?.complete !== true || metadata.discarded || metadata.error) continue;
    newest = {name:entry.name, directory, savedAt:stat.mtimeMs, count:metadata.joint_samples};
  }
  if (!newest) throw new Error('没有完整保存的示教片段');
  const rows = readFileSync(join(newest.directory, 'joints.jsonl'), 'utf8').trim().split('\n').map(line => JSON.parse(line));
  if (rows.length < 2 || rows.length !== newest.count) throw new Error(`${newest.name} 的关节记录不完整`);
  return {name:newest.name, rows};
}

export async function startTeachingRecorder({
  root = defaultRoot,
  python = '/usr/bin/python3',
  testSource = false,
} = {}) {
  mkdirSync(root, {recursive:true});
  const directory = mkdtempSync(join(root, 'episode-'));
  const cameraScript = fileURLToPath(new URL('./python/teaching_camera.py', import.meta.url));
  const child = spawn(python, [cameraScript, directory, ...(testSource ? ['--test-source'] : [])], {
    stdio:['ignore','pipe','pipe'],
  });
  let stderr = '', cameraExit, count = 0, cameraPairs = 0;
  child.stderr.on('data', data => { stderr = (stderr+data).slice(-1200); });
  const ended = new Promise(resolve => {
    child.once('error', error => { cameraExit = error.message; resolve(); });
    child.once('close', code => { cameraExit = code === 0 ? '' : stderr.trim() || `摄像头进程退出 ${code}`; resolve(); });
  });

  async function finish(reason = '', {discarded = false} = {}) {
    const cameraFailed = cameraExit;
    if (cameraExit === undefined) child.kill('SIGTERM');
    const force = setTimeout(() => child.kill('SIGKILL'), 1500);
    await ended;
    clearTimeout(force);
    const error = reason || cameraFailed || cameraExit ||
      (count < 2 ? '关节样本不足' : cameraPairs < 2 ? '双相机样本不足' : '');
    writeFileSync(join(directory,'episode.json'), JSON.stringify({
      version:2, cameras:['front','wrist'], complete:!discarded && !error, discarded, joint_samples:count,
      camera_pairs:cameraPairs, error,
    }, null, 2));
    return {name:basename(directory), directory, count, discarded, error};
  }

  const lines = createInterface({input:child.stdout});
  let latest = null;
  let timeout;
  const ready = await Promise.race([
    new Promise(resolve => lines.on('line', text => {
      let pair;
      try { pair = JSON.parse(text); } catch { return; }
      if (/^frames\/front\/\d+\.jpg$/.test(pair?.front) &&
          /^frames\/wrist\/\d+\.jpg$/.test(pair?.wrist)) {
        latest = {front:pair.front, wrist:pair.wrist};
        cameraPairs++;
        resolve(true);
      }
    })),
    ended.then(() => false),
    new Promise(resolve => { timeout=setTimeout(() => resolve(false), 6000); }),
  ]);
  clearTimeout(timeout);
  if (!ready) {
    lines.close();
    const details = cameraExit || '未收到双路同步画面，请检查两台相机及其占用状态';
    await finish(details);
    throw new Error(details);
  }

  return {
    get frames() { return latest; },
    preview(view, frame = null) {
      const name = frame ?? latest?.[view];
      if (!name?.startsWith(`frames/${view}/`) || !/^frames\/(front|wrist)\/\d+\.jpg$/.test(name)) return null;
      return readFileSync(join(directory,name));
    },
    add(timestampMs,samples,angles) {
      if (cameraExit !== undefined) throw new Error(cameraExit || '摄像头提前关闭');
      appendFileSync(join(directory,'joints.jsonl'),JSON.stringify({
        timestamp_ms:timestampMs, angle_deg:angles, position_raw:samples.map(sample=>sample.position),
      })+'\n');
      count++;
      return count;
    },
    finish: async (reason, options) => {
      try { return await finish(reason, options); }
      finally { lines.close(); }
    },
  };
}
