import { Box3, CylinderGeometry, MathUtils, Mesh, MeshStandardMaterial, Scene, Vector3 } from 'three';
import { SERVO_JOINTS } from './servoAngleControls.js';

export function setupDualArmView({ robot, scene, ground, camera, controls }) {
  const comparison = new Scene();
  comparison.background = scene.background;
  for (const light of scene.children.filter(child => child.isLight)) comparison.add(light.clone());
  comparison.add(ground.clone());

  const models = { leader: robot.clone(), follower: robot.clone() };
  for (const model of Object.values(models)) {
    for (const { name } of SERVO_JOINTS) model.joints[name].setJointValue(0);
    model.updateMatrixWorld(true);
  }
  const neutral = new Box3().setFromObject(models.leader);
  const size = neutral.getSize(new Vector3());
  const separation = Math.max(size.x, size.z, size.y * 0.8) * 1.5;
  const colors = { leader: 0x53cad4, follower: 0xf4ae61 };
  const baseSize = Math.max(size.x, size.z) * 0.32;
  for (const [role, model] of Object.entries(models)) {
    model.position.x += separation / 2 * (role === 'leader' ? -1 : 1);
    comparison.add(model);
    const base = new Mesh(new CylinderGeometry(baseSize, baseSize, 0.035, 48),
      new MeshStandardMaterial({ color: colors[role], roughness: 0.8 }));
    base.position.set(model.position.x, 0.019, model.position.z);
    comparison.add(base);
  }
  const bounds = new Box3().setFromObject(models.leader).union(new Box3().setFromObject(models.follower));
  const center = bounds.getCenter(new Vector3());
  const viewSize = bounds.getSize(new Vector3());
  let saved = null;
  const isActive = () => saved !== null;

  function resize(fit = false) {
    if (!isActive()) return;
    const width = window.innerWidth;
    const height = window.innerHeight;
    const panel = document.getElementById('controlPanel').getBoundingClientRect();
    const narrow = width <= 760;
    const left = narrow || panel.width === 0 ? 0 : Math.min(panel.right + 16, width * 0.55);
    const bottom = narrow && panel.height > 0 ? Math.min(height * 0.60, height - panel.top + 16) : 0;
    camera.setViewOffset(width, height, -left / 2, bottom / 2, width, height);
    if (fit) {
      const slope = Math.tan(MathUtils.degToRad(camera.fov) / 2);
      const distance = Math.max(viewSize.x / (2 * slope * (width-left) / height),
        viewSize.y / (2 * slope * (height-bottom) / height)) * 1.3 + viewSize.z / 2;
      controls.target.copy(center);
      camera.position.copy(center).add(new Vector3(0.12, 0.30, 1).normalize().multiplyScalar(distance));
      controls.update();
    }
  }

  function show(visible) {
    if (visible === isActive()) return;
    if (visible) {
      saved = { position: camera.position.clone(), target: controls.target.clone() };
      resize(true);
    } else {
      camera.clearViewOffset();
      camera.position.copy(saved.position);
      controls.target.copy(saved.target);
      saved = null;
      controls.update();
    }
  }

  function applyAngles(model, angles) {
    SERVO_JOINTS.forEach(({ name }, i) => {
      if (Number.isFinite(angles[i])) {
        const joint = model.joints[name];
        joint.ignoreLimits = true;
        joint.setJointValue(MathUtils.degToRad(angles[i]));
      }
    });
  }
  window.addEventListener('dual-arm-view', ({ detail }) => {
    show(detail.visible);
    if (!isActive()) return;
    for (const role of Object.keys(models)) applyAngles(models[role], detail[role]);
  });
  return { comparison, isActive, resize: () => resize(true) };
}
