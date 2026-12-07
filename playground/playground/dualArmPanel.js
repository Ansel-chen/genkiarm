import { SERVO_JOINTS } from './servoAngleControls.js';
import { DIRECTIONS } from './hardwarePolicy.js';

const fresh = (timestamp, now) => timestamp && now - timestamp <= 1000;

export function dualArmAngles(state, signs, now = Date.now()) {
  const leaderSamples = fresh(state.leaderView?.updatedAt, now) ? state.leaderView.samples : [];
  const followerSamples = fresh(state.updatedAt, now) ? state.samples : [];
  return {
    leader: SERVO_JOINTS.map((_, i) => {
      const raw = leaderSamples?.find(axis => axis.id === i + 7)?.position;
      return Number.isInteger(raw) ? (raw - 2048) * 360 / 4096 * DIRECTIONS[i] * signs[i] : null;
    }),
    follower: SERVO_JOINTS.map((_, i) => followerSamples?.find(axis => axis.id === i + 1)?.angle ?? null),
  };
}

export function setupDualArmPanel(request, cancelManualInput) {
  const element = id => document.getElementById(id);
  const axes = element('teleopAxes');
  if (!axes) return null;
  axes.innerHTML = SERVO_JOINTS.map(({ label }, i) => `<tr><td>${label.split(' · ')[1]}<small>${i+7} → ${i+1} 号</small></td>
    <td id="teleopLeaderAngle${i}">—</td><td id="teleopFollowerAngle${i}">—</td>
    <td><select id="teleopDirection${i}" aria-label="${label}跟随方向"><option value="1">同向</option><option value="-1">反向</option></select></td></tr>`).join('');
  const signs = SERVO_JOINTS.map((_, i) => element(`teleopDirection${i}`));
  const leaderAngles = SERVO_JOINTS.map((_, i) => element(`teleopLeaderAngle${i}`));
  const followerAngles = SERVO_JOINTS.map((_, i) => element(`teleopFollowerAngle${i}`));
  const cameraStart = element('cameraPreviewStart');
  const cameraStop = element('cameraPreviewStop');
  const cameraStatus = element('cameraPreviewStatus');
  const views = element('cameraPreviewViews');
  const images = { front: element('cameraPreviewFront'), wrist: element('cameraPreviewWrist') };
  const start = element('teleopStart');
  const stop = element('teleopStop');
  const status = element('teleopStatus');
  const leaderStatus = element('teleopLeaderStatus');
  const panel = element('hardwareTeleopMode');
  const legend = element('dualArmLegend');
  const task = element('teleopRecordTask');
  const recordStart = element('teleopRecordStart');
  const recordSave = element('teleopRecordSave');
  const recordDiscard = element('teleopRecordDiscard');
  const recordStatus = element('teleopRecordStatus');
  const recordViews = element('teleopRecordViews');
  const recordImages = { front: element('teleopRecordFront'), wrist: element('teleopRecordWrist') };
  const recordCameraStop = element('teleopRecordCameraStop');
  const recordCameraStatus = element('teleopRecordCameraStatus');
  let recordCameraHasFrames = false;
  let cameraPhase = 'off';
  let cameraBusy = false;
  let teleopBusy = false;
  let teleopMessage = '';
  let hardware = {};
  let online = false;
  let available = false;
  let cameraBlocked = false;
  let visible = false;
  let recordBusy = false;
  let recordError = '';

  function directionValues() { return signs.map(field => Number(field.value) === -1 ? -1 : 1); }

  function render() {
    const recording = hardware.teleopRecording;
    const camera = hardware.teleopCamera;
    cameraStart.disabled = !online || cameraBusy || cameraBlocked || !!recording || !!camera || cameraPhase !== 'off';
    cameraStop.disabled = !online || cameraBusy || cameraPhase === 'off';
    panel.hidden = !visible;
    legend.hidden = !visible;
    document.body.classList.toggle('dual-arm-mode', visible);
    const angles = dualArmAngles(online && hardware.connected ? hardware : {}, directionValues());
    const leaderReady = angles.leader.every(Number.isFinite);
    start.disabled = !visible || !available || !leaderReady || teleopBusy || recordBusy || !!hardware.teleop;
    stop.disabled = !online || !hardware.owned || !hardware.teleop || hardware.teleop.phase === 'stopping';
    signs.forEach(field => { field.disabled = !!hardware.teleop || teleopBusy || recordBusy; });
    const format = angle => Number.isFinite(angle) ? `${angle.toFixed(2)}°` : '—';
    leaderAngles.forEach((cell, i) => { cell.textContent = format(angles.leader[i]); });
    followerAngles.forEach((cell, i) => { cell.textContent = format(angles.follower[i]); });
    leaderStatus.textContent = leaderReady ? '主臂角度按当前零位和所选方向换算。' :
      hardware.leaderView?.error || (hardware.connected ? '正在等待读取主臂角度…' : '连接机械臂后读取两臂角度。');
    element('dualArmLeaderCaption').textContent = leaderReady ? '主臂 · 7–12 号' : '主臂 · 等待实时角度';
    element('dualArmFollowerCaption').textContent = angles.follower.every(Number.isFinite) ?
      '从臂 · 1–6 号' : '从臂 · 等待实时角度';
    const view = new Event('dual-arm-view');
    Object.defineProperty(view, 'detail', { value: { visible, ...angles } });
    window.dispatchEvent(view);
    status.textContent = {
      starting: '正在读取两臂状态…',
      active: '跟随中。移动示教臂，点击停止可让执行臂保持当前位置。',
      stopping: '正在停止遥操作…',
    }[hardware.teleop?.phase] || teleopMessage || (hardware.connected ? '等待开始遥操作。' : '请先连接执行臂。');
    const canStartRecording = hardware.teleop?.phase === 'active' || (available && leaderReady && !hardware.teleop);
    recordStart.disabled = !online || !hardware.owned || !canStartRecording ||
      cameraBlocked || cameraBusy || !!recording || teleopBusy || recordBusy || !task.value.trim();
    recordSave.disabled = !online || recordBusy || recording?.phase !== 'recording';
    recordDiscard.disabled = recordSave.disabled;
    task.disabled = !!recording || recordBusy;
    const saved = hardware.teleopRecordingResult;
    recordStatus.textContent = {
      starting: '正在打开两路相机…',
      recording: recording?.count > 0 ? `正在录制 · ${recording.fps} FPS · ${recording.count} 条关节记录` :
        `双摄已就绪 · ${recording?.fps} FPS。移动主臂后开始记录动作。`,
      saving: '正在结束本段录制…',
    }[recording?.phase] || recordError || (saved?.discarded ? '本段已标记为废弃。' :
      saved?.error ? `本段未完成：${saved.error}` :
      saved?.name ? `已保存 ${saved.name} · ${saved.count} 条关节记录` :
      !online || !hardware.connected ? '请先连接机械臂。' :
      !hardware.owned ? '请在连接机械臂的页面录制。' :
      cameraBlocked ? '请先结束 ACT 预览或其他录制。' :
      !task.value.trim() ? '填写任务描述后即可录制。' :
      !canStartRecording ? '等待主臂反馈或当前操作结束。' :
      cameraPhase !== 'off' ? '开始录制会接管本页的双摄预览。' :
      camera ? '双摄已开启，可开始下一段录制。' : '开始录制会打开双摄，并在就绪后启动遥操作。');
    recordViews.hidden = !camera && !recordCameraHasFrames;
    recordCameraStop.disabled = !online || !camera || !!recording || recordBusy || camera.phase === 'closing';
    recordCameraStatus.textContent = camera?.phase === 'ready' ? `双摄预览 · ${camera.fps} FPS` :
      camera?.phase === 'closing' ? '正在关闭相机…' : '正在等待两路画面…';
  }
  signs.forEach(field => field.addEventListener('change', render));

  function clearFrames() {
    views.hidden = true;
    Object.values(images).forEach(img => img.removeAttribute('src'));
  }
  function clearCameras(message) {
    cameraPhase = 'off';
    cameraStatus.textContent = message;
    clearFrames();
  }

  cameraStart.addEventListener('click', async () => {
    cameraBusy = true;
    cameraPhase = 'starting';
    cameraStatus.textContent = '正在打开两台摄像头…';
    render();
    try { await request('camera_preview_start'); }
    catch (error) { clearCameras(error.message); }
    finally { cameraBusy = false; render(); }
  });
  cameraStop.addEventListener('click', async () => {
    cameraBusy = true;
    render();
    try {
      await request('camera_preview_stop');
      clearCameras('摄像头预览已关闭。');
    } catch (error) { cameraStatus.textContent = error.message; }
    finally { cameraBusy = false; render(); }
  });
  start.addEventListener('click', async () => {
    teleopBusy = true;
    teleopMessage = '';
    cancelManualInput();
    render();
    try {
      await request('teleop_start', {
        signs: directionValues(),
      });
    } catch (error) { teleopMessage = error.message; }
    finally { teleopBusy = false; render(); }
  });
  async function stopTeleop() {
    try { await request('teleop_stop'); }
    catch (error) { teleopMessage = error.message; render(); }
  }
  stop.addEventListener('click', stopTeleop);
  async function recordCommand(op, args) {
    recordBusy = true;
    recordError = '';
    render();
    try { await request(op, args); }
    catch (error) { recordError = error.message; }
    finally { recordBusy = false; render(); }
  }
  task.addEventListener('input', render);
  recordStart.addEventListener('click', () => {
    if (!hardware.teleop) cancelManualInput();
    void recordCommand('teleop_record_start', {
      task: task.value, signs: directionValues(),
    });
  });
  recordSave.addEventListener('click', () => void recordCommand('teleop_record_save'));
  recordDiscard.addEventListener('click', () => void recordCommand('teleop_record_discard'));
  recordCameraStop.addEventListener('click', () => void recordCommand('camera_preview_stop'));
  function clearRecordingImages() {
    recordCameraHasFrames = false;
    for (const img of Object.values(recordImages)) img.removeAttribute('src');
  }
  function showCameraImages(targets, message) {
    if (!Number.isInteger(message.liveFrame) || typeof message.token !== 'string') return false;
    for (const [view, img] of Object.entries(targets)) {
      // Keep at most one pending image request for each view.
      if (img.complete === false && img.getAttribute('src')) continue;
      const params = new URLSearchParams({kind:'live', view, token:message.token, frame:message.liveFrame});
      img.src = `/teaching-preview.jpg?${params}`;
    }
    return true;
  }
  document.addEventListener('visibilitychange', () => {
    if (document.hidden && hardware.owned && hardware.teleop) void stopTeleop();
  });

  return {
    update(state, isOnline, canStart, camerasInUse, modeSelected) {
      hardware = state;
      online = isOnline;
      available = canStart;
      cameraBlocked = camerasInUse;
      visible = modeSelected;
      render();
    },
    isCameraActive() { return cameraPhase !== 'off'; },
    receive(message) {
      if (message.type === 'teleop-status') teleopMessage = message.message;
      if (message.type === 'camera-preview') {
        if (message.placement === 'teleop') {
          if (message.closed || message.retry || message.error) clearRecordingImages();
          if (message.error) recordError = message.error;
          if (showCameraImages(recordImages, message)) {
            recordCameraHasFrames = true;
          }
        } else if (cameraPhase !== 'off') {
          if (message.closed) clearCameras(message.moved ? '摄像头已切换到录制。' : '摄像头预览已关闭。');
          else if (message.error) clearCameras(message.error);
          else if (message.retry) {
            cameraPhase = 'starting';
            cameraStatus.textContent = '摄像头连接中断，正在自动重试…';
            clearFrames();
          } else if (showCameraImages(images, message)) {
            cameraPhase = 'active';
            cameraStatus.textContent = `两台摄像头正在预览 · ${message.fps} FPS`;
            views.hidden = false;
          }
        }
      }
      render();
    },
    disconnected() {
      clearCameras('本地服务已断开。');
      clearRecordingImages();
      teleopMessage = '';
      recordError = '';
    },
  };
}
