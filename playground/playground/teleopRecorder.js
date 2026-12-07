import { mkdirSync, mkdtempSync, renameSync, writeFileSync } from 'node:fs';
import { appendFile, writeFile } from 'node:fs/promises';
import { basename, join } from 'node:path';
import { fileURLToPath } from 'node:url';

const defaultRoot = fileURLToPath(new URL('./teaching_recordings/', import.meta.url));
const views = ['front', 'wrist'];
const maxPendingFrames = 12;
const maxPendingSamples = 120;

export function startTeleopRecorder({ root = defaultRoot, fps, task }) {
  if (![25, 30].includes(fps)) throw new Error('双摄帧率尚未确认');
  const destination = join(root, 'teleop');
  mkdirSync(destination, { recursive: true });
  const directory = mkdtempSync(join(destination, 'episode-'));
  for (const view of views) mkdirSync(join(directory, 'frames', view), { recursive: true });
  const captureLog = join(directory, 'camera.jsonl');
  const jointsLog = join(directory, 'joints.jsonl');
  const metadataPath = join(directory, 'episode.json');
  const metadata = { version: 3, mode: 'teleop', task, fps, cameras: views };
  writeFileSync(metadataPath, JSON.stringify({
    ...metadata, complete: false, discarded: false, error: '录制未正常结束',
  }, null, 2));
  let count = 0, pending = 0, pendingSamples = 0, nextFrame = 0;
  let firstSampleAt, lastSampleAt, lastCameraAt;
  let queue = Promise.resolve();
  let jointQueue = Promise.resolve();
  let queueError;
  let saving;
  const recordedTimes = [];

  function addFrame({ frames, fps: frameFps, timestampsMs }) {
    if (queueError) throw queueError;
    if (frameFps !== fps) throw new Error('录制期间双摄帧率改变');
    if (!views.every(view => Number.isFinite(timestampsMs?.[view]))) throw new Error('摄像头帧缺少时间戳');
    const timestamp = (timestampsMs.front + timestampsMs.wrist) / 2;
    if (lastCameraAt != null && timestamp <= lastCameraAt) throw new Error('摄像头帧时间戳不连续');
    if (pending >= maxPendingFrames) throw new Error('相机写入磁盘过慢');
    const buffers = Object.fromEntries(views.map(view => [view, Buffer.from(frames[view], 'base64')]));
    const frameName = String(nextFrame++).padStart(6, '0') + '.jpg';
    const images = Object.fromEntries(views.map(view => [view, `frames/${view}/${frameName}`]));
    lastCameraAt = timestamp;
    pending++;
    queue = queue.then(async () => {
      if (queueError) return;
      // Wait for both writes even if one fails, then record only complete pairs.
      const written = await Promise.allSettled(views.map(view => writeFile(join(directory, images[view]), buffers[view])));
      const failure = written.find(result => result.status === 'rejected');
      if (failure) throw failure.reason;
      await appendFile(captureLog, JSON.stringify({ timestamp_ms: timestamp, images, timestamps_ms: timestampsMs }) + '\n');
      recordedTimes.push(timestamp);
    }).catch(error => { queueError = error; }).finally(() => pending--);
  }

  function finish(reason = '', { discarded = false } = {}) {
    saving ??= (async () => {
      await Promise.all([queue, jointQueue]);
      let error = reason || queueError?.message || (count < 2 ? '关节样本不足' : '');
      if (!error && !discarded && recordedTimes.filter(at => at >= firstSampleAt && at <= lastSampleAt).length < 3) {
        error = '有从臂目标的同步画面少于三对';
      }
      const stagedMetadata = metadataPath + '.tmp';
      writeFileSync(stagedMetadata, JSON.stringify({
        ...metadata,
        complete: !discarded && !error, discarded, joint_samples: count, camera_pairs: recordedTimes.length, error,
      }, null, 2));
      renameSync(stagedMetadata, metadataPath);
      return { name: basename(directory), directory, count, discarded, error, fps };
    })();
    return saving;
  }

  return {
    fps,
    get error() { return queueError?.message; },
    addFrame,
    finish,
    add(timestampMs, samples, angles, action) {
      if (queueError) throw queueError;
      if (!Array.isArray(action) || action.length !== 6 || !action.every(Number.isFinite)) {
        throw new Error('缺少从臂已确认的六轴目标');
      }
      if (pendingSamples >= maxPendingSamples) throw new Error('关节数据写入磁盘过慢');
      const row = JSON.stringify({
        timestamp_ms: timestampMs, angle_deg: angles, position_raw: samples.map(sample => sample.position),
        action_deg: action,
      }) + '\n';
      pendingSamples++;
      jointQueue = jointQueue.then(() => {
        if (!queueError) return appendFile(jointsLog, row);
      }).catch(error => { queueError = error; }).finally(() => pendingSamples--);
      firstSampleAt ??= timestampMs;
      lastSampleAt = timestampMs;
      return ++count;
    },
  };
}
