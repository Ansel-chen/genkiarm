import assert from 'node:assert/strict';
import test from 'node:test';
import { createKinematicsService } from '../kinematicsService.js';

test('常驻 Python 正解支持并发请求、亚 0.1° 角度与错误后继续计算', async t => {
  const service = createKinematicsService();
  t.after(() => service.close());
  const [zero, turned] = await Promise.all([
    service.calculate([0, 0, 0, 0, 0, 0]),
    service.calculate([0, 0, 0, 0, 0, 0.04]),
  ]);
  const expected = [-12.770044093825392, 2.288131903111935, 515.0050605606313];
  zero.xyz_mm.forEach((value, i) => assert.ok(Math.abs(value - expected[i]) < 1e-9));
  const theta = 0.04 * Math.PI / 180;
  const [, y, z] = zero.tip_offset_m;
  const expectedY = (-0.0132 + y * Math.cos(theta) - z * Math.sin(theta)) * 1000;
  assert.ok(Math.abs(turned.xyz_mm[1] - expectedY) < 1e-9);
  assert.ok(Math.abs(turned.xyz_mm[1] - zero.xyz_mm[1]) > 0.05);
  await assert.rejects(service.calculate([100, 0, 0, 0, 0, 0]), /-90/);
  const recovered = await service.calculate([0, 0, 0, 0, 0, 0]);
  assert.deepEqual(recovered, zero);
});

test('Python 不可用时明确报错，关闭后不能再创建请求', async () => {
  const service = createKinematicsService({ python: '/not-an-installed-kinematics-python' });
  try {
    await assert.rejects(service.calculate([0, 0, 0, 0, 0, 0]), /Python/);
  } finally {
    service.close();
  }
  await assert.rejects(service.calculate([0, 0, 0, 0, 0, 0]), /关闭/);
});

test('Python 服务支持目标逆解和闭合的固定指尖路径', async t => {
  const service = createKinematicsService();
  t.after(() => service.close());
  const result = await service.inverse([100, 50, 350], [0, 0, 0, 0, 0, 0], true);
  assert.equal(result.success, true);
  assert.ok(result.error < 0.1);
  assert.equal(result.angles_deg[5], 0);
  const path = await service.fixedTip(result.angles_deg);
  assert.equal(path.available, true);
  assert.deepEqual(path.frames[0], path.frames.at(-1));
  assert.ok(path.max_sampled_error_mm <= 0.2);
  const orientation = await service.fixedTip(result.angles_deg, 'orientation');
  assert.equal(orientation.motion, 'orientation');
  assert.equal(orientation.available, true);
  assert.deepEqual(orientation.frames[0], orientation.frames.at(-1));
  assert.ok(orientation.max_orientation_change_deg > 30);
});

test('hardware FK keeps out-of-limit measured poses, while IK targets obey application limits',async t=>{
  const service=createKinematicsService();t.after(()=>service.close());const angles=[0,97,-100,-101,-9,.6];
  const actual=await service.calculate(angles,{hardware:true});assert.ok(actual.xyz_mm.every(Number.isFinite));
  await assert.rejects(service.inverse(actual.xyz_mm,angles,true,{hardware:true,continuous:true}),/限位/);
  const solution=await service.inverse([100,50,350],[0,0,0,0,0,.6],true,{hardware:true,continuous:true});
  assert.equal(solution.success,true);assert.ok(solution.error<=.1);assert.ok(Math.abs(solution.angles_deg[5]-.6)<1e-8);
  assert.ok(solution.angles_deg.slice(0,5).every(v=>v>=-90&&v<=90));
  await assert.rejects(service.inverse(actual.xyz_mm,[0,0,0,0,0,91],true,{hardware:true}),/限位/);
});
