import test from 'node:test';
import assert from 'node:assert/strict';
import { HardwareController, rawAngle, angleRaw, DEFAULT_DIRECTIONS } from '../hardwareController.js';
function fixture() {
  const calls = [];
  const samples = Array.from({ length: 6 }, (_, i) => ({ id: i + 1, position: 2048, voltage: 6.8, temperature: 30, torque: 0, status: 0 }));
  const io = { async call(op, args) {
    calls.push({ op, args });
    if (op === 'read') return structuredClone(samples);
    if (op === 'arm') samples[args.id - 1].torque = 1;
    if (op === 'move') samples[args.id - 1].position = args.position;
    if (op === 'release') samples.forEach(s => { s.torque = 0; });
    return true;
  } };
  let now = 1000;
  return { c: new HardwareController(io, () => now), samples, calls, tick: n => { now += n; } };
}
test('connect/poll are strictly read-only; actual feedback determines displayed position', async () => {
  const { c, samples, calls } = fixture(); await c.connect();
  samples[2].position = 2162; await c.poll();
  assert.ok(c.snapshot().samples[2].angle < -10);
  assert.equal(c.snapshot().samples[2].torque, 0);
  assert.deepEqual(calls.map(x => x.op), ['connect', 'read', 'read']);
});
test('calibrated conversion supports reversed direction without wraparound', () => {
  assert.equal(rawAngle(2048, -1), 0);
  assert.equal(angleRaw(45, -1), 1536);
  assert.equal(rawAngle(1536, -1), 45);
  assert.throws(() => angleRaw(200, 1));
});
test('arming requires support/direction and preloads ONLY the selected joint at its actual position', async () => {
  const { c, calls } = fixture(); await c.connect();
  await assert.rejects(c.arm({ id: 2, supported: false }));
  await assert.rejects(c.arm({ id: 2, supported: true }));
  c.configure({ id: 2, direction: -1, verified: false }); await c.arm({ id: 2, supported: true });
  assert.deepEqual(calls.filter(x => x.op === 'arm'), [{ op: 'arm', args: { id: 2, position: 2048 } }]);
  await assert.rejects(c.arm({ id: 3, supported: true }));
});
test('read-only, oversized steps and accumulated commissioning movement are blocked', async () => {
  const { c, calls } = fixture(); await c.connect();
  await assert.rejects(c.move({ id: 1, delta: .5 }));
  c.configure({ id: 1, direction: 1, verified: false }); await c.arm({ id: 1, supported: true });
  await assert.rejects(c.move({ id: 1, angle: 2 }));
  await assert.rejects(c.move({ id: 1, delta: 5 }));
  for (let i = 0; i < 3; i++) await c.move({ id: 1, delta: .5 });
  await assert.rejects(c.move({ id: 1, delta: .5 }));
  assert.equal(calls.filter(x => x.op === 'move').length, 3);
});
test('gripper rejects negative angles and invalid ranges, supports reversed opening direction', async () => {
  const { c, calls } = fixture(); await c.connect();
  assert.throws(() => c.configure({ id: 6, direction: 1, verified: true, min: -1, max: 30 }));
  assert.throws(() => c.configure({ id: 6, direction: 1, verified: true, min: 1, max: 30 }));
  c.configure({ id: 6, direction: -1, verified: true, min: 0, max: 30 }); await c.arm({ id: 6, supported: true });
  await assert.rejects(c.move({ id: 6, delta: -.5 })); await c.move({ id: 6, delta: .5 });
  assert.ok(calls.find(x => x.op === 'move').args.position < 2048);
});
test('verified targets stay bounded and feedback is distinct from requested angle', async () => {
  const { c } = fixture(); await c.connect();
  c.configure({ id: 1, direction: 1, min: -5, max: 5, verified: true }); await c.arm({ id: 1, supported: true });
  await assert.rejects(c.move({ id: 1, angle: 2 })); await c.move({ id: 1, angle: 1 });
  assert.equal(c.snapshot().samples[0].position, 2059);
  assert.notEqual(c.snapshot().samples[0].angle, 1);
});
test('stale/faulted/undervoltage feedback locks control without speculative recovery moves', async () => {
  const { c, samples, calls, tick } = fixture(); await c.connect();
  tick(1000); assert.throws(() => c.configure({ id: 1, direction: 1, verified: false }));
  await c.poll(); c.configure({ id: 1, direction: 1, verified: false }); await c.arm({ id: 1, supported: true });
  samples[0].voltage = 4.2; await assert.rejects(c.move({ id: 1, delta: .5 }));
  assert.equal(c.armed, null); assert.equal(c.needsStop, true);
  assert.equal(c.snapshot().readErrorCount, 1);
  assert.match(c.snapshot().lastReadFault.error, /4.2V/);
  assert.equal(calls.filter(x => x.op === 'move').length, 0);
});
test('stop holds selected joint; release requires support; reconnect discards control permissions', async () => {
  const { c, calls } = fixture(); await c.connect();
  c.configure({ id: 3, direction: 1, verified: false }); await c.arm({ id: 3, supported: true });
  await c.stop(); assert.deepEqual(calls.find(x => x.op === 'hold').args, { id: 3 });
  await assert.rejects(c.release({ supported: false })); await c.release({ supported: true });
  await c.disconnect(); await c.connect(); assert.equal(c.maps[2].direction, null); assert.equal(c.armed, null);
});

test('arm profile reverses feedback for IDs1–5 only, survives reconnect, and uses the same inverse for commands', async () => {
  const { c, samples, calls } = fixture(); await c.connect();
  samples.forEach(s => { s.position = 2162; }); await c.poll();
  const angles = c.snapshot().samples.map(s => s.angle);
  assert.ok(angles.slice(0, 5).every(a => a < -10)); assert.ok(angles[5] > 10);
  assert.ok(c.snapshot().samples.every(s => !s.directionVerified));
  await assert.rejects(c.arm({ id: 1, supported: true }));
  await c.disconnect(); await c.connect();
  assert.deepEqual(c.snapshot().samples.map(s => s.angle), angles);
  c.configure({ id: 1, direction: DEFAULT_DIRECTIONS[0], verified: false });
  await c.arm({ id: 1, supported: true }); await c.move({ id: 1, delta: .5 });
  assert.ok(calls.find(x => x.op === 'move').args.position < 2162);
  assert.ok(c.snapshot().samples[0].angle > angles[0]);
});

test('telemetry reports actual sample cadence and resets it on disconnect', async () => {
  const { c, tick } = fixture(); await c.connect();
  assert.equal(c.snapshot().sampleHz, null);
  tick(25); await c.poll();
  assert.equal(c.snapshot().sampleHz, 40);
  assert.ok(c.snapshot().readDurationMs >= 0);
  await c.disconnect(); assert.equal(c.snapshot().sampleHz, null);
});

test('absolute input works during commissioning and keeps per-step/cumulative/quantized bounds', async () => {
  const { c, samples, calls } = fixture(); samples[4].position = 2152; await c.connect();
  c.configure({ id: 5, direction: -1, verified: false }); await c.arm({ id: 5, supported: true });
  await c.move({ id: 5, angle: -8.6 });
  assert.equal(calls.find(x => x.op === 'move').args.position, 2146);
  assert.equal(c.snapshot().samples[4].position, 2146);
  await c.move({ id: 5, angle: -8 });
  await assert.rejects(c.move({ id: 5, angle: -7.1 }));
  assert.equal(calls.filter(x => x.op === 'move').length, 2);
  assert.ok(samples.filter(s => s.id !== 5).every(s => s.position === 2048 && s.torque === 0));
});
test('unverified absolute goals still reject gripper negatives and quantization beyond commissioning range', async () => {
  const { c, calls } = fixture(); await c.connect();
  c.configure({ id: 6, direction: 1, verified: false }); await c.arm({ id: 6, supported: true });
  await assert.rejects(c.move({ id: 6, angle: -.5 }));
  await c.move({ id: 6, angle: 1 });
  await c.move({ id: 6, angle: 1.9 });
  await assert.rejects(c.move({ id: 6, angle: 2 }), /量化后目标超出/);
  assert.equal(calls.filter(x => x.op === 'move').length, 2);
});
