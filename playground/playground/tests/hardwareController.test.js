import test from 'node:test';
import assert from 'node:assert/strict';
import { HardwareController, rawAngle, angleRaw, targetPositions } from '../hardwareController.js';
import { JOINT_LIMITS, STANDBY_ANGLES, alarmMessage, motionBlockReason } from '../hardwarePolicy.js';
function fixture() {
  const calls=[]; const samples=Array.from({length:6},(_,i)=>({id:i+1,position:2048,voltage:6.9,temperature:30,torque:0,status:0}));
  let failRead=false, failRun=false, now=1000;
  const io={async call(op,args){calls.push({op,args});if(op==='read'){if(failRead)throw new Error('checksum');return structuredClone(samples);}if(op==='run'){samples.forEach(s=>s.torque=1);if(failRun)throw new Error('write reply lost');}return true;}};
  return {io,c:new HardwareController(io,()=>now),calls,samples,tick:n=>now+=n,failRead:v=>failRead=v,failRun:v=>failRun=v};
}
test('connect and telemetry stay read-only; the model follows measured positions with corrected directions',async()=>{
  const {c,samples,calls}=fixture();await c.connect();samples.forEach(s=>s.position=2162);await c.poll();
  const angles=c.snapshot().samples.map(s=>s.angle);assert.ok(angles.slice(0,4).every(a=>a< -10));assert.ok(angles[5]>10);
  assert.deepEqual(calls.map(x=>x.op),['connect','read','read']);assert.ok(samples.every(s=>s.torque===0));
});
test('Run accepts a complete large-angle pose directly, without support/arming/travel/step gates',async()=>{
  const {c,calls}=fixture();await c.connect();await c.run({angles:[45,-30,60,15,-20,10]});
  assert.deepEqual(calls.find(x=>x.op==='run').args.positions,[1536,2389,1365,1877,2332,2162]);
  assert.ok(!calls.some(x=>['arm','configure','move'].includes(x.op)));
});
test('all six targets validate before any write: finite numbers, encodable angle and gripper closed boundary',async()=>{
  const {c,calls}=fixture();await c.connect();
  for(const angles of [[0],[0,0,0,0,0,-1.001],[0,0,0,0,0,NaN],['0',0,0,0,0,0],[0,0,0,0,0,180]])await assert.rejects(c.run({angles}));
  assert.equal(calls.filter(x=>x.op==='run').length,0);
  assert.equal(rawAngle(2048,-1),0);assert.equal(angleRaw(45,-1),1536);
  assert.deepEqual(targetPositions([0,0,0,0,0,0]),[2048,2048,2048,2048,2105,2048]);
});
test('goal submission never replaces actual feedback; reached is based on all measured positions',async()=>{
  const {c,samples}=fixture();await c.connect();await c.run({angles:[30,0,0,0,0,0]});
  assert.equal(c.snapshot().samples[0].angle,0);assert.equal(c.running,true);
  samples[0].position=1707;samples[4].position=2105;await c.poll();assert.equal(c.running,false);assert.ok(c.snapshot().samples[0].angle>29.9);
});
test('Stop works before Run, after a transient read error and after an uncertain write',async()=>{
  const f=fixture();const {c,calls}=f;await c.connect();await c.stop();
  await c.run({angles:[20,0,0,0,0,0]});f.failRead(true);await assert.rejects(c.poll());
  assert.equal(c.running,true);assert.match(c.snapshot().lastReadFault.error,/checksum/);
  f.failRead(false);await c.stop();assert.equal(c.running,false);
  f.failRun(true);await assert.rejects(c.run({angles:[40,0,0,0,0,0]}));assert.equal(c.running,true);
  await c.stop();assert.equal(c.running,false);assert.equal(calls.filter(x=>x.op==='stop').length,3);
});
test('a failed fresh read prevents sending a new Run without permanently locking controls',async()=>{
  const f=fixture();await f.c.connect();f.failRead(true);await assert.rejects(f.c.run({angles:Array(6).fill(0)}));
  assert.equal(f.calls.filter(x=>x.op==='run').length,0);f.failRead(false);await f.c.run({angles:[10,0,0,0,0,0]});
  assert.equal(f.calls.filter(x=>x.op==='run').length,1);
});
test('measured rate is retained and disconnect clears pose state',async()=>{
  const {c,tick}=fixture();await c.connect();tick(50);await c.poll();assert.equal(c.snapshot().sampleHz,20);
  await c.disconnect();assert.equal(c.snapshot().sampleHz,null);assert.deepEqual(c.snapshot().samples,[]);
});

function simpleKinematics() {
  return { calculate:async angles=>({xyz_mm:angles.slice(0,3)}), inverse:async(target,initial)=>({success:true,error:0,angles_deg:[...target,0,0,initial[5]]}) };
}
test('XYZ mode solves from actual feedback, keeps gripper, and sends quantized goals with speed profile',async()=>{
  const f=fixture();f.samples[5].position=2162;const c=new HardwareController(f.io,undefined,simpleKinematics());await c.connect();
  const result=await c.run_xyz({target_xyz_mm:[30,20,10],speed_mm_s:10});
  const sent=f.calls.find(x=>x.op==='run').args;assert.equal(sent.positions[5],2162);assert.ok(sent.speeds_deg_s.every(v=>v>0&&v<=60));
  assert.ok(result.inverseResult.error_mm<.1);assert.deepEqual(result.cartesianTarget,[30,20,10]);assert.deepEqual(result.xyz_mm,[0,0,0]);
});
test('failed IK never sends motion and Stop cancels a late IK result',async()=>{
  const f=fixture();const kine=simpleKinematics();kine.inverse=async()=>({success:false,error:123});
  const c=new HardwareController(f.io,undefined,kine);await c.connect();await assert.rejects(c.run_xyz({target_xyz_mm:[1000,0,0]}),/未发送/);assert.equal(f.calls.some(x=>x.op==='run'),false);
  let enter,finish;const entered=new Promise(r=>enter=r);const gate=new Promise(r=>finish=r);
  kine.inverse=async()=>{enter();await gate;return{success:true,angles_deg:[1,0,0,0,0,0]};};
  const request=c.run_xyz({target_xyz_mm:[1,0,0]});await entered;await c.stop();finish();await assert.rejects(request,error=>error.cancelled===true);
  assert.equal(f.calls.some(x=>x.op==='run'),false);assert.equal(c.planning,false);
});
test('joint speed is carried to the SDK and invalid speeds are rejected before writes',async()=>{
  const f=fixture();await f.c.connect();await f.c.run({angles:[45,0,0,0,0,0],speed_deg_s:12});
  assert.deepEqual(f.calls.find(x=>x.op==='run').args.speeds_deg_s,Array(6).fill(12));
  await assert.rejects(f.c.run({angles:Array(6).fill(0),speed_deg_s:0}));assert.equal(f.calls.filter(x=>x.op==='run').length,1);
});

test('all command targets use joint limits, but measured out-of-range angles stay visible and Stop works',async()=>{
  const f=fixture();await f.c.connect();
  assert.deepEqual(targetPositions([-90,90,-90,90,-90,90]),[3072,1024,3072,1024,3129,3072]);
  for(let i=0;i<6;i++) for(const angle of [JOINT_LIMITS[i][0]-.001,JOINT_LIMITS[i][1]+.001]) {
    const angles=Array(6).fill(0);angles[i]=angle;await assert.rejects(f.c.run({angles}),/软件限位/);
  }
  assert.equal(f.calls.some(x=>x.op==='run'),false);
  f.samples[2].position=3206;await f.c.poll();assert.ok(f.c.snapshot().samples[2].angle < -100);
  await f.c.stop();assert.equal(f.c.running,false);
});

test('alarming replies remain fresh telemetry; a faulted Connect stays read-only and new Run is rejected',async()=>{
  const f=fixture();f.samples[2].status=32;f.samples[2].torque=1;await f.c.connect();
  f.tick(50);f.samples[2].position=3206;const state=await f.c.poll();
  assert.equal(state.updatedAt,1050);assert.ok(state.samples[2].angle < -100);
  assert.equal(state.readErrorCount,0);assert.match(state.error,/3号负载过载/);assert.equal(state.deviceFaults[0].code,32);
  assert.deepEqual(f.calls.map(x=>x.op),['connect','read','read']);
  await assert.rejects(f.c.run({angles:Array(6).fill(0)}),/过载/);assert.equal(f.calls.some(x=>x.op==='run'),false);
  await f.c.stop();assert.equal(f.c.running,false);assert.match(f.c.snapshot().error,/过载/);
});

test('a new alarm cancels motion and holds once, without clearing protection or repeatedly retrying Stop',async()=>{
  const f=fixture();await f.c.connect();await f.c.run({angles:[10,0,0,0,0,0]});
  f.samples[2].status=32;f.tick(50);let state=await f.c.poll();
  assert.equal(state.running,false);assert.equal(state.targets,null);assert.equal(state.faultGeneration,1);
  assert.equal(f.calls.filter(x=>x.op==='stop').length,1);
  f.tick(50);state=await f.c.poll();assert.equal(state.updatedAt,1100);assert.equal(state.readErrorCount,0);
  assert.equal(f.calls.filter(x=>x.op==='stop').length,1);
  f.samples[2].status=0;await f.c.poll();assert.equal(f.c.snapshot().error,null);
  assert.equal(f.calls.filter(x=>x.op==='run').length,1); // clearing the alarm never resumes an old goal
});

test('a failed automatic hold does not hide the alarming position or count it as a read fault',async()=>{
  const f=fixture();const call=f.io.call;f.io.call=async(op,args)=>{if(op==='stop')throw new Error('hold unconfirmed');return call(op,args);};
  await f.c.connect();await f.c.run({angles:[10,0,0,0,0,0]});f.samples[2].status=32;f.tick(50);
  const state=await f.c.poll();assert.equal(state.updatedAt,1050);assert.equal(state.samples.length,6);
  assert.match(state.stopWarning,/hold unconfirmed/);assert.match(state.error,/负载过载/);assert.equal(state.readErrorCount,0);
  await assert.rejects(f.c.stop(),/停止未完全确认/);
});

test('XYZ never sends an out-of-limit solution, including continuous drag/keyboard requests',async()=>{
  const f=fixture();const kine=simpleKinematics();kine.inverse=async()=>({success:true,angles_deg:[0,0,-110,0,0,0]});
  const c=new HardwareController(f.io,undefined,kine);await c.connect();
  for(const continuous of [false,true])await assert.rejects(c.run_xyz({target_xyz_mm:[1,0,0],continuous}),/软件限位/);
  assert.equal(f.calls.some(x=>x.op==='run'),false);
});

test('alarm invalidates pending IK and fresh-rate display expires with stale feedback',async()=>{
  const f=fixture();let enter,finish;const entered=new Promise(r=>enter=r),gate=new Promise(r=>finish=r);
  const kine=simpleKinematics();kine.inverse=async()=>{enter();await gate;return{success:true,angles_deg:[1,0,0,0,0,0]};};
  const c=new HardwareController(f.io,()=>5000,kine);await c.connect();
  const pending=c.run_xyz({target_xyz_mm:[1,0,0]});await entered;f.samples[2].status=32;await c.poll();finish();
  await assert.rejects(pending,error=>error.cancelled===true);assert.equal(f.calls.some(x=>x.op==='run'),false);
  assert.equal(alarmMessage(32),'负载过载');assert.match(alarmMessage(48),/未知报警/);
  assert.match(motionBlockReason(c.snapshot()),/负载过载/);
  assert.match(motionBlockReason({updatedAt:1,samples:[]},1002),/过期/);
  f.tick(50);await f.c.connect();f.tick(50);await f.c.poll();assert.equal(f.c.snapshot().sampleHz,20);
  f.tick(1500);assert.equal(f.c.snapshot().sampleHz,null);
});

test('standby uses the saved six joint angles and requested speed, even when actual feedback is outside target limits',async()=>{
  const f=fixture();f.samples[1].position=1011;f.samples[2].position=3206;await f.c.connect();
  assert.deepEqual(STANDBY_ANGLES,[0,90,-90,-90,0,0]);
  await f.c.standby({speed_deg_s:12,angles:Array(6).fill(10)});
  const sent=f.calls.find(x=>x.op==='run').args;
  assert.deepEqual(sent.positions,[2048,1024,3072,3072,2105,2048]);assert.deepEqual(sent.speeds_deg_s,Array(6).fill(12));
  await f.c.stop();assert.equal(f.c.running,false);
});

test('standby respects a new fault or failed fresh read and never bypasses the normal preflight',async()=>{
  const f=fixture();await f.c.connect();f.samples[2].status=32;
  await assert.rejects(f.c.standby(),/过载/);assert.equal(f.calls.some(x=>x.op==='run'),false);
  f.samples[2].status=0;f.failRead(true);await assert.rejects(f.c.standby(),/checksum/);
  assert.equal(f.calls.some(x=>x.op==='run'),false);
});
