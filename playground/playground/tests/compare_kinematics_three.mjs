// 使用前端实际依赖的 URDFJoint（四元数实现）独立核对 Python 的矩阵实现。
import { readFileSync } from 'node:fs';
import { Euler, Object3D, Vector3 } from 'three';
import { URDFJoint } from 'urdf-loader/src/URDFClasses.js';

const { joints, cases } = JSON.parse(readFileSync(0, 'utf8'));
const root = new Object3D();
let parent = root;
const chain = joints.map(spec => {
  const joint = new URDFJoint();
  joint.jointType = 'revolute';
  joint.position.set(...spec.xyz);
  joint.quaternion.setFromEuler(new Euler(...spec.rpy, 'ZYX'));
  joint.axis.set(...spec.axis);
  joint.limit.lower = spec.lower;
  joint.limit.upper = spec.upper;
  parent.add(joint);
  parent = joint;
  return joint;
});

const results = cases.map(({ angles, offset }) => {
  chain.forEach((joint, i) => joint.setJointValue(angles[i] * Math.PI / 180));
  root.updateMatrixWorld(true);
  return new Vector3(...offset).applyMatrix4(parent.matrixWorld).toArray();
});
process.stdout.write(JSON.stringify(results));
