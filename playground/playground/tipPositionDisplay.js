import { Mesh, MeshBasicMaterial, SphereGeometry } from 'three';

export function setupTipPositionDisplay(robot) {
  const outputs = ['X', 'Y', 'Z'].map(axis => document.getElementById(`tipPosition${axis}`));
  const status = document.getElementById('tipPositionStatus');
  const panel = document.getElementById('tipPositionPanel');
  const marker = new Mesh(new SphereGeometry(0.0025, 16, 12), new MeshBasicMaterial({
    color: 0x50e3f0, depthTest: false, transparent: true, opacity: 0.95,
  }));
  marker.name = 'finger-tip-marker';
  marker.renderOrder = 10;
  marker.visible = false;
  // 从 Python 获取同一个指尖局部偏移，挂在手指上逐帧跟随，避免 10 Hz 回包造成标记拖尾。
  robot.links.zhua.add(marker);

  return {
    apply(result) {
      outputs.forEach((output, index) => {
        const value = result.xyz_mm[index];
        output.value = (Math.abs(value) < 0.0005 ? 0 : value).toFixed(3);
      });
      marker.position.set(...result.tip_offset_m);
      marker.visible = true;
      panel.dataset.state = 'ready';
      status.textContent = 'Python 正解 · 青色圆点为计算的指尖位置';
    },
    error(message) {
      outputs.forEach(output => { output.value = '—'; });
      panel.dataset.state = 'error';
      status.textContent = message;
      marker.visible = false;
    },
  };
}
