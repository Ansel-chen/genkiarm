import test from 'node:test';
import assert from 'node:assert/strict';
import { HardwareController, rawAngle, jointAngle, angleRaw, targetPositions, COUNTS_PER_DEGREE } from '../hardwareController.js';
import { JOINT_LIMITS, STANDBY_ANGLES, alarmMessage, motionBlockReason } from '../hardwarePolicy.js';
function fixture() {
  const calls=[]; const samples=Array.from({length:6},(_,i)=>({id:i+1,position:2048,voltage:6.9,temperature:30,torque:0,status:0}));
  samples[4].position=2105;
  const pidRows=Array.from({length:6},(_,i)=>({id:i+1,P:32,I:0,D:32,lock:1,mode:0,alarm:0}));let baseline=[];
  const pid=()=>({rows:structuredClone(pidRows),baseline:structuredClone(baseline)});
  let failRead=false, failRun=false, now=1000;
  const io={async call(op,args){calls.push({op,args});if(op==='connect'){baseline=structuredClone(pidRows);return{pid:pid()};}if(op==='pid_read')return pid();if(op==='pid_set'){pidRows.forEach(row=>Object.assign(row,args));return{...pid(),verified:true};}if(op==='pid_restore'){pidRows.forEach((row,i)=>Object.assign(row,baseline[i]));return{...pid(),verified:true};}if(op==='read'){if(failRead)throw new Error('checksum');return structuredClone(samples);}if(op==='run'){samples.forEach(s=>s.torque=1);if(failRun)throw new Error('write reply lost');}return true;}};
  return {io,c:new HardwareController(io,()=>now),calls,samples,pidRows,tick:n=>now+=n,failRead:v=>failRead=v,failRun:v=>failRun=v};
}
test('connect and telemetry stay read-only; the model follows measured positions with corrected directions',async()=>{
  const {c,samples,calls}=fixture();await c.connect();samples.forEach(s=>s.position=2162);await c.poll();
  const angles=c.snapshot().samples.map(s=>s.angle);assert.ok(angles.slice(0,4).every(a=>a< -10));assert.ok(angles[5]>10);
  assert.ok(Math.abs(angles[4]-(rawAngle(2162,-1)+5))<1e-10);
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
  assert.equal(targetPositions([0,0,0,0,0,-1])[5],2037);
  assert.equal(rawAngle(2048,-1),0);assert.equal(angleRaw(45,-1),1536);
  assert.deepEqual(targetPositions([0,0,0,0,0,0]),[2048,2048,2048,2048,2105,2048]);
});
test('goal submission never replaces actual feedback; reached is based on all measured positions',async()=>{
  const {c,samples}=fixture();await c.connect();await c.run({angles:[30,0,0,0,0,0]});
  assert.equal(c.snapshot().samples[0].angle,0);assert.equal(c.running,true);
  samples[0].position=1707;await c.poll();assert.equal(c.running,false);assert.ok(c.snapshot().samples[0].angle>29.9);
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
  const f=fixture();f.samples[5].position=2047;const c=new HardwareController(f.io,undefined,simpleKinematics());await c.connect();
  const result=await c.run_xyz({target_xyz_mm:[30,20,10],speed_mm_s:10});
  const sent=f.calls.find(x=>x.op==='run').args;assert.equal(sent.positions[5],2047);assert.ok(sent.speeds_deg_s.every(v=>v>0&&v<=60));
  assert.ok(result.inverseResult.error_mm<.1);assert.deepEqual(result.cartesianTarget,[30,20,10]);assert.deepEqual(result.xyz_mm,[0,0,0]);
});
test('gamepad gripper-only commands keep the other five joints, and XYZ can move while opening',async()=>{
  const f=fixture();
  f.samples[5].position=2046; // slightly negative closed reading
  const kine=simpleKinematics();
  kine.gamepadStep=async (angles,delta)=>({
    angles_deg:[angles[0]+.5,...angles.slice(1)],
    xyz_mm:delta, line_xyz_mm:[0,0,0], error_mm:0, limited:false,
  });
  let now=1000;
  const c=new HardwareController(f.io,()=>now,kine);
  await c.connect();
  const jog=(direction,gripper)=>c.run_gamepad({direction,gripper,speed_mm_s:20});
  const writes=()=>f.calls.filter(x=>x.op==='run').map(x=>x.args);
  await jog([0,0,0],-1);
  assert.equal(writes().length,0);
  await jog([0,0,0],1);
  assert.deepEqual(writes()[0].positions.slice(0,5),f.samples.slice(0,5).map(s=>s.position));
  assert.ok(writes()[0].positions[5]>2048);
  const result=await jog([1,0,0],1);
  assert.deepEqual(result.cartesianTarget,[3,0,0]);
  assert.ok(writes()[1].positions[0]<2048 && writes()[1].positions[5]>2048);
  assert.ok(writes()[1].speeds_deg_s.every(speed=>speed<=12));
  const pendingGoal=await jog([1,0,0],1);
  assert.equal(pendingGoal.gamepadWaiting,true);
  assert.equal(writes().length,2);
  now+=900;
  assert.match((await jog([1,0,0],1)).gamepadLimit,/未跟上/);
  assert.equal(writes().length,2);
  f.samples[5].position=2050;
  await jog([0,0,0],-1);
  assert.equal(writes().at(-1).positions[5],2048);
  await assert.rejects(jog([1,1,0],0),/手柄控制参数无效/);
  assert.equal(writes().length,3);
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
  assert.deepEqual(targetPositions([-95,96,-101,-102,-95,90]),[3128,956,3197,3208,3185,3072]);
  assert.deepEqual(targetPositions([95,-96,101,102,95,-1]),[968,3140,899,888,1024,2037]);
  for (let i=0;i<6;i++) for (const angle of JOINT_LIMITS[i]) {
    const angles=Array(6).fill(0);angles[i]=angle;
    const actual=jointAngle(targetPositions(angles)[i],i);
    assert.ok(actual>=JOINT_LIMITS[i][0]&&actual<=JOINT_LIMITS[i][1]);assert.ok(Math.abs(actual-angle)<360/4096);
  }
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
  const f=fixture();const kine=simpleKinematics();kine.inverse=async()=>({success:true,angles_deg:[0,0,JOINT_LIMITS[2][0]-.1,0,0,0]});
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

test('drag can request faster Cartesian motion while default XYZ and keyboard retain the 60 degree per second cap',async()=>{
  const f=fixture();const c=new HardwareController(f.io,undefined,simpleKinematics());await c.connect();
  await c.run_xyz({target_xyz_mm:[30,0,0],speed_mm_s:300});
  const normal=f.calls.filter(x=>x.op==='run').at(-1).args.speeds_deg_s;
  assert.ok(normal.every(v=>v<=60));
  await c.run_xyz({target_xyz_mm:[30,0,0],speed_mm_s:300,joint_speed_cap_deg_s:180});
  const fast=f.calls.filter(x=>x.op==='run').at(-1).args.speeds_deg_s;
  assert.ok(fast[0]>normal[0]*2.9);assert.ok(fast.every(v=>v<=180));
  for(const cap of [0,181,NaN,'180'])await assert.rejects(c.run_xyz({target_xyz_mm:[30,0,0],speed_mm_s:500,joint_speed_cap_deg_s:cap}),/关节速度上限/);
  await assert.rejects(c.run_xyz({target_xyz_mm:[30,0,0],speed_mm_s:501}),/末端速度/);
  assert.equal(f.calls.filter(x=>x.op==='run').length,2);
});

test('joint 5 software zero maps old -5 degrees to model zero in feedback, FK, IK and inverse commands',async()=>{
  const f=fixture();const seen=[];const kine=simpleKinematics();const calculate=kine.calculate;
  kine.calculate=async angles=>{seen.push([...angles]);return calculate(angles);};
  let initial;kine.inverse=async(target,angles)=>{initial=[...angles];return{success:true,angles_deg:[...target,0,0,angles[5]]};};
  const c=new HardwareController(f.io,undefined,kine);await c.connect();
  assert.ok(Math.abs(c.snapshot().samples[4].angle)<.088);assert.ok(Math.abs(seen[0][4])<.088);
  assert.equal(jointAngle(2048,4),5);assert.equal(jointAngle(2048,3),0);
  const result=await c.run_xyz({target_xyz_mm:[1,0,0]});
  assert.ok(Math.abs(initial[4])<.088);assert.equal(f.calls.find(x=>x.op==='run').args.positions[4],2105);
  assert.ok(Math.abs(result.inverseResult.angles_deg[4])<.088);
});

test('PID table is captured read-only at Connect, applies all and restores heterogeneous original gains without motion',async()=>{
  const f=fixture();f.pidRows[3].I=32;await f.c.connect();
  assert.equal(f.c.snapshot().pid.rows[3].I,32);assert.equal(f.calls.some(x=>x.op==='pid_set'),false);
  await f.c.pid_set({P:24,I:2,D:40});assert.ok(f.c.snapshot().pid.rows.every(row=>row.I===2));
  await f.c.pid_restore();assert.equal(f.c.snapshot().pid.rows[3].I,32);assert.equal(f.c.snapshot().pid.rows[0].I,0);
  assert.equal(f.calls.some(x=>['run','stop','standby'].includes(x.op)),false);
});

test('PID edits validate integers and require stopped motion; Read remains available during motion',async()=>{
  const f=fixture();await f.c.connect();
  for(const values of [{P:32,I:255,D:32},{P:32,I:.5,D:32},{P:32,I:0,D:32,id:4}])await assert.rejects(f.c.pid_set(values),/整数/);
  f.c.running=true;await assert.rejects(f.c.pid_set({P:32,I:1,D:32}),/停止/);await assert.rejects(f.c.pid_restore(),/停止/);
  await f.c.pid_read();assert.equal(f.calls.some(x=>['pid_set','pid_restore'].includes(x.op)),false);
});

test('partial PID update is displayed as actual rows and is never reported as all applied',async()=>{
  const f=fixture();await f.c.connect();const call=f.io.call;
  f.io.call=async(op,args)=>op==='pid_set'?{rows:f.pidRows.map(row=>({...row,I:row.id<3?2:0})),baseline:f.c.pid.baseline,verified:false,errors:['3号写入未确认']}:call(op,args);
  await assert.rejects(f.c.pid_set({P:32,I:2,D:32}),/PID未全部确认/);
  assert.equal(f.c.snapshot().pid.rows[0].I,2);assert.equal(f.c.snapshot().pid.rows[2].I,0);
});

test('ACT targets outside a software limit are clamped instead of aborting',async()=>{
  const f=fixture();await f.c.connect();
  await f.c.runActTarget([0,0,0,-500,0,0]);
  const sent=f.calls.find(x=>x.op==='act_target');
  assert.equal(sent.args.angles[3],JOINT_LIMITS[3][0]);
  const clips=f.c.snapshot().lastActClip.clips;
  assert.ok(clips.some(item=>item.joint===4&&item.applied===JOINT_LIMITS[3][0]));
});
