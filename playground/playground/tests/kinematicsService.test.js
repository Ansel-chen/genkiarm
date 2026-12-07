import assert from 'node:assert/strict';
import test from 'node:test';
import { createKinematicsService } from '../kinematicsService.js';
import { JOINT_LIMITS } from '../hardwarePolicy.js';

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
  const solution=await service.inverse([100,50,350],[0,0,0,0,0,-.6],true,{hardware:true,continuous:true});
  assert.equal(solution.success,true);assert.ok(solution.error<=.1);assert.ok(Math.abs(solution.angles_deg[5]+.6)<1e-8);
  assert.ok(solution.angles_deg.every((v,i)=>v>=JOINT_LIMITS[i][0]&&v<=JOINT_LIMITS[i][1]));
  await assert.rejects(service.inverse(actual.xyz_mm,[0,0,0,0,0,-1.01],true,{hardware:true}),/限位/);
  await assert.rejects(service.inverse(actual.xyz_mm,[0,0,0,0,0,91],true,{hardware:true}),/限位/);
});

test('hardware IK accepts the standby feedback slightly beyond 90 degrees within the configured limits',async t=>{
  const service=createKinematicsService();t.after(()=>service.close());
  const angles=[0,91.14,-90.44,-89.91,0,0];
  const actual=await service.calculate(angles,{hardware:true});
  const target=[...actual.xyz_mm];target[0]+=1;
  const solution=await service.inverse(target,angles,true,{hardware:true,continuous:true});
  assert.equal(solution.success,true);assert.ok(solution.error<=.1);
  assert.ok(solution.angles_deg.every((v,i)=>v>=JOINT_LIMITS[i][0]&&v<=JOINT_LIMITS[i][1]));assert.equal(solution.angles_deg[5],0);
});

test('gamepad steps from the measured standby pose stay bounded and reverse away from a limit',async t=>{
  const service=createKinematicsService();t.after(()=>service.close());
  const start=[-.087890625,91.318359375,-90.087890625,-90.615234375,-.09765625,-.17578125];
  const {xyz_mm:anchor}=await service.calculate(start,{hardware:true});
  for(const [axis, sign] of [[0,1],[0,-1],[1,1],[1,-1],[2,1],[2,-1]]){
    const delta=[0,0,0];delta[axis]=sign*1.2;
    let q=start, last=anchor, steps=0, limited=false;
    for(;steps<(axis===0&&sign===1?140:45);steps++){
      const move=await service.gamepadStep(q,delta,anchor);
      if(move.limited){limited=true;break;}
      assert.ok(move.xyz_mm[axis]*sign>last[axis]*sign);
      assert.ok(Math.hypot(...move.xyz_mm.map((v,i)=>i===axis?0:v-anchor[i]))<=.751);
      assert.ok(move.angles_deg.slice(0,5).every((angle,i)=>Math.abs(angle-q[i])<1.25&&angle>=JOINT_LIMITS[i][0]&&angle<=JOINT_LIMITS[i][1]));
      assert.equal(move.angles_deg[5],start[5]);
      q=move.angles_deg;last=move.xyz_mm;
    }
    assert.ok(steps>20);
    if(axis===0&&sign===1)assert.equal(limited,true);
    const reverse=await service.gamepadStep(q,delta.map(value=>-value));
    assert.equal(reverse.limited,false);
    assert.ok(reverse.xyz_mm[axis]*sign<last[axis]*sign);
  }
});
