import assert from 'node:assert/strict';
import test from 'node:test';
import { gamepadMotion, setupGamepadCartesianControls } from '../gamepadCartesianControls.js';

function xbox() {
  return { index:0, id:'Xbox', axes:[0,0], buttons:Array.from({length:8}, () => ({pressed:false})) };
}

test('Xbox uses X/B left/right, Y/A forward/back, and the left stick and triggers', () => {
  const pad = xbox();
  for (const [index, expected] of [[2,[0,1,0]], [1,[0,-1,0]], [3,[1,0,0]], [0,[-1,0,0]]]) {
    pad.buttons[index].pressed = true;
    assert.deepEqual(gamepadMotion(pad).direction.map(v=>v||0), expected);
    pad.buttons[index].pressed = false;
  }
  pad.axes[1] = -.10;
  assert.equal(gamepadMotion(pad).direction[2],0);
  pad.axes[1] = -1;
  assert.equal(gamepadMotion(pad).direction[2],1);
  pad.axes[1] = 1;
  assert.equal(gamepadMotion(pad).direction[2],-1);
  pad.buttons[6].pressed = true;
  assert.equal(gamepadMotion(pad).gripper,1);
  pad.buttons[7].pressed = true;
  assert.equal(gamepadMotion(pad).gripper,0);
  pad.buttons[6].pressed = false;
  assert.equal(gamepadMotion(pad).gripper,-1);
});

test('held inputs need a neutral state before moving, and release, Stop and disconnect cancel motion', async t => {
  const oldWindow = globalThis.window;
  const oldDocument = globalThis.document;
  t.after(() => { globalThis.window = oldWindow; globalThis.document = oldDocument; });
  const fields = new Map([['hardwareMode',{value:'gamepad'}],['hardwareSpeed',{value:'20'}]]);
  globalThis.window = new EventTarget();
  globalThis.document = Object.assign(new EventTarget(), {
    hasFocus:()=>true,
    getElementById(id) {
      if (!fields.has(id)) fields.set(id,{});
      return fields.get(id);
    },
  });
  let pad = xbox();
  const events = [];
  let finish;
  const controls = setupGamepadCartesianControls({
    getPad:()=>pad,
    getState:()=>({connected:true,online:true,updatedAt:Date.now()}),
    send(op,args) {
      events.push([op,args]);
      if (op === 'run_gamepad') return new Promise(resolve => { finish=resolve; });
      return Promise.resolve();
    },
  });
  const idle = () => new Promise(setImmediate);
  pad.buttons[3].pressed = true;
  controls.update(0);
  assert.equal(events.length,0);
  pad.buttons[3].pressed = false;
  controls.update(10);
  pad.buttons[3].pressed = true;
  controls.update(20);
  controls.update(120);
  assert.equal(events.length,1);
  assert.equal(events[0][0],'run_gamepad');
  assert.equal(events[0][1].direction[0],1);
  pad.buttons[3].pressed = false;
  controls.update(140);
  assert.equal(events.at(-1)[0],'stop');
  finish({xyz_mm:[1,2,3]});
  await idle();
  assert.equal(fields.get('hardwareX').value,undefined);
  pad.buttons[0].pressed = true;
  controls.update(240);
  window.dispatchEvent(new Event('hardware-stop'));
  finish();
  await idle();
  controls.update(360);
  assert.equal(events.length,3);
  pad.buttons[0].pressed = false;
  controls.update(470);
  pad.buttons[6].pressed = true;
  controls.update(570);
  assert.equal(events.at(-1)[1].gripper,1);
  pad = null;
  controls.update(680);
  assert.equal(events.at(-1)[0],'stop');
  finish();
});

test('limit rejection is reevaluated on each command and does not latch stop', async t => {
  const oldWindow = globalThis.window;
  const oldDocument = globalThis.document;
  t.after(() => { globalThis.window = oldWindow; globalThis.document = oldDocument; });
  const fields = new Map([['hardwareMode',{value:'gamepad'}],['hardwareSpeed',{value:'8'}]]);
  globalThis.window = new EventTarget();
  globalThis.document = Object.assign(new EventTarget(), {
    hasFocus:()=>true,
    getElementById(id) {
      if (!fields.has(id)) fields.set(id,{});
      return fields.get(id);
    },
  });
  const pad = xbox();
  const commands = [];
  let forwardBlocked = false;
  const controls = setupGamepadCartesianControls({
    getPad:()=>pad,
    getState:()=>({connected:true,online:true,updatedAt:Date.now()}),
    async send(op,args) {
      commands.push([op,args]);
      return forwardBlocked && args?.direction[0] > 0 ? {gamepadLimit:'前方受限'} : {};
    },
  });
  controls.update(0);
  pad.buttons[3].pressed = true;
  controls.update(100);
  await new Promise(setImmediate);
  forwardBlocked = true;
  controls.update(200);
  await new Promise(setImmediate);
  controls.update(300);
  await new Promise(setImmediate);
  assert.deepEqual(commands.map(([op])=>op),['run_gamepad','run_gamepad','stop','run_gamepad']);
  assert.equal(fields.get('hardwareGamepadStatus').textContent,'前方受限');
  pad.buttons[3].pressed = false;
  pad.buttons[0].pressed = true;
  controls.update(400);
  assert.equal(commands.at(-1)[1].direction[0],-1);
  await new Promise(setImmediate);
  assert.equal(fields.get('hardwareGamepadStatus').textContent,'手柄控制中。');
  pad.buttons[0].pressed = false;
  pad.buttons[3].pressed = true;
  forwardBlocked = false;
  controls.update(500);
  assert.equal(commands.at(-1)[1].direction[0],1);
});
