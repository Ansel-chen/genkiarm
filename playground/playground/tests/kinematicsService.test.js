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
