import assert from 'node:assert/strict';
import { createServer } from 'node:http';
import { once, on } from 'node:events';
import test from 'node:test';
import { WebSocket } from 'ws';
import { attachServoWebSocketServer } from '../servoWebSocketServer.js';
import { validateAngleCommand } from '../servoProtocol.js';

async function fixture(t, timeout = 1000) {
  const http = createServer();
  const bridge = attachServoWebSocketServer(http, { acknowledgementTimeout: timeout });
  http.listen(0, '127.0.0.1');
  await once(http, 'listening');
  t.after(async () => { bridge.close(); await new Promise(resolve => http.close(resolve)); });
  return async (role = 'controller') => {
    const socket = new WebSocket(`ws://127.0.0.1:${http.address().port}/servo-ws?role=${role}`);
    const messages = on(socket, 'message');
    await once(socket, 'open');
    const next = async () => JSON.parse((await messages.next()).value[0].toString());
    const hello = await next();
    assert.equal(hello.role, role);
    return { socket, next, send: value => socket.send(JSON.stringify(value)) };
  };
}

test('协议：六角度、端点、精度和默认即时模式', () => {
  assert.deepEqual(validateAngleCommand({ type: 'set_angles', angles: [-90, 90, 0, 12.34, -30, 45] }), {
    type: 'set_angles', angles: [-90, 90, 0, 12.3, -30, 45], smooth: false,
  });
  for (const angles of [[0], [91, 0, 0, 0, 0, 0], [-90.01, 0, 0, 0, 0, 0],
    ['1', 0, 0, 0, 0, 0], [NaN, 0, 0, 0, 0, 0], [true, 0, 0, 0, 0, 0]]) {
    assert.throws(() => validateAngleCommand({ type: 'set_angles', angles }));
  }
  assert.throws(() => validateAngleCommand({ type: 'set_angles', angles: [0, 0, 0, 0, 0, 0], smooth: 'false' }));
});

test('Python 控制端 → 多个浏览器，确认来自真正的浏览器执行回包', async t => {
  const connect = await fixture(t);
  const controller = await connect();
  const a = await connect('viewer');
  const b = await connect('viewer');
  controller.send({ type: 'set_angles', id: 'one', angles: [10, -20, 30, -40, 90, -90] });
  const commandA = await a.next();
  const commandB = await b.next();
  assert.deepEqual(commandA, commandB);
  assert.equal(commandA.smooth, false);
  a.send({ type: 'apply_result', request_id: commandA.request_id, ok: true });
  const ack = await controller.next();
  assert.equal(ack.id, 'one');
  assert.equal(ack.status, 'applied');
  assert.equal(ack.viewers, 2);
  assert.deepEqual(ack.angles, commandA.angles);
});

test('无浏览器时只缓存最新命令，刷新/晚连接浏览器恢复最新姿态', async t => {
  const connect = await fixture(t);
  const controller = await connect();
  for (const angle of [10, 20]) {
    controller.send({ type: 'set_angles', angles: Array(6).fill(angle) });
    assert.equal((await controller.next()).status, 'queued');
  }
  const viewer = await connect('viewer');
  assert.deepEqual((await viewer.next()).angles, Array(6).fill(20));
});

test('错误 JSON/非法角度不会广播，连接仍能继续使用', async t => {
  const connect = await fixture(t);
  const controller = await connect();
  controller.socket.send('{bad json');
  assert.equal((await controller.next()).type, 'error');
  controller.send({ type: 'set_angles', id: 'invalid', angles: Array(6).fill(100) });
  assert.equal((await controller.next()).id, 'invalid');
  const viewer = await connect('viewer');
  controller.send({ type: 'set_angles', id: 'valid', angles: Array(6).fill(0), smooth: true });
  const command = await viewer.next();
  assert.equal(command.id, 'valid');
  viewer.send({ type: 'apply_result', request_id: command.request_id, ok: true });
  assert.equal((await controller.next()).status, 'scheduled');
});

test('浏览器拒绝执行、断线与不回包均返回错误，不伪报执行成功', async t => {
  const connect = await fixture(t, 100);
  const controller = await connect();
  const viewer = await connect('viewer');
  controller.send({ type: 'set_angles', id: 'blocked', angles: Array(6).fill(0) });
  const first = await viewer.next();
  viewer.send({ type: 'apply_result', request_id: first.request_id, ok: false, error: '真实机械臂已连接' });
  assert.equal((await controller.next()).message, '真实机械臂已连接');
  controller.send({ type: 'set_angles', id: 'timeout', angles: Array(6).fill(1) });
  await viewer.next();
  assert.equal((await controller.next()).type, 'error');
  controller.send({ type: 'set_angles', id: 'closed', angles: Array(6).fill(2) });
  await viewer.next();
  viewer.socket.close();
  assert.match((await controller.next()).message, /断开/);
});

test('浏览器坐标查询调用 Python 正解，不量化角度，也不覆盖运动命令缓存', async t => {
  const connect = await fixture(t);
  const viewer = await connect('viewer');
  viewer.send({ type: 'get_position', id: 'tip', angles: [0, 0, 0, 0, 0, 0.04] });
  const result = await viewer.next();
  assert.equal(result.type, 'position');
  assert.equal(result.id, 'tip');
  assert.equal(result.reference_frame, 'Base');
  assert.equal(result.unit, 'mm');
  assert.equal(result.angles[5], 0.04);
  const [, y, z] = result.tip_offset_m;
  const radians = 0.04 * Math.PI / 180;
  assert.ok(Math.abs(result.xyz_mm[1] - (-0.0132 + y * Math.cos(radians) - z * Math.sin(radians)) * 1000) < 1e-9);
  // 如果查询被当成运动命令缓存，新接入浏览器会先收到这个错误的 set_angles。
  const another = await connect('viewer');
  another.send({ type: 'get_position', id: 'second', angles: [0, 0, 0, 0, 0, 0] });
  assert.equal((await another.next()).type, 'position');
});

test('可视化逆解协议返回求解与锁定规划，非法目标不会执行', async t => {
  const connect = await fixture(t);
  const viewer = await connect('viewer');
  viewer.send({ type: 'solve_ik', id: 'ik', angles: [0, 0, 0, 0, 0, 0], target_xyz_mm: [100, 50, 350], keep_gripper: true });
  const result = await viewer.next();
  assert.equal(result.type, 'ik_result');
  assert.equal(result.success, true);
  assert.equal(result.angles_deg[5], 0);
  viewer.send({ type: 'plan_fixed_tip', id: 'hold', angles: result.angles_deg });
  const path = await viewer.next();
  assert.equal(path.type, 'fixed_tip_plan');
  assert.equal(path.available, true);
  viewer.send({ type: 'plan_fixed_tip', id: 'orientation', angles: result.angles_deg, motion: 'orientation' });
  const orientation = await viewer.next();
  assert.equal(orientation.motion, 'orientation');
  assert.equal(orientation.available, true);
  viewer.send({ type: 'plan_fixed_tip', id: 'bad-mode', angles: result.angles_deg, motion: 'unknown' });
  assert.equal((await viewer.next()).type, 'error');
  viewer.send({ type: 'solve_ik', id: 'bad', angles: [0, 0, 0, 0, 0, 0], target_xyz_mm: ['100', 50, 350] });
  assert.equal((await viewer.next()).type, 'error');
});
