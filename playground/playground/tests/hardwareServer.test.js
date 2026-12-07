import test from 'node:test';
import assert from 'node:assert/strict';
import {createServer} from 'node:http';
import {once,on} from 'node:events';
import {WebSocket} from 'ws';
import {attachHardwareServer} from '../hardwareServer.js';
import {COUNTS_PER_DEGREE,targetPositions} from '../hardwareController.js';
async function fixture(t,{blockSecondRead=false,kinematicsFactory,recordingFactory,replayLoader,followRun=false,actPreviewFactory,actInferenceFactory,pollMs=10}={}){
 const http=createServer();const calls=[];let reads=0;let transactions=0;let maxConcurrent=0;
 const samples=Array.from({length:6},(_,i)=>({id:i+1,position:2048,voltage:6.9,status:0,torque:0}));
 const pidRows=Array.from({length:6},(_,i)=>({id:i+1,P:32,I:0,D:32}));const baseline=structuredClone(pidRows);
 const pid=()=>({rows:structuredClone(pidRows),baseline:structuredClone(baseline),verified:true});
 let release;const gate=new Promise(r=>release=r);let started;const readStarted=new Promise(r=>started=r);
 const bridge=attachHardwareServer(http,{pollMs,kinematicsFactory,recordingFactory,replayLoader,actPreviewFactory,actInferenceFactory,ioFactory:()=>({close(){},async call(op,args){calls.push({op,args});transactions++;maxConcurrent=Math.max(maxConcurrent,transactions);try{if(op==='connect')return{pid:pid()};if(op==='pid_set'){pidRows.forEach(row=>Object.assign(row,args));return pid();}if(op==='pid_restore'){pidRows.forEach((row,i)=>Object.assign(row,baseline[i]));return pid();}if(op==='pid_read')return pid();if(op==='read'){if(++reads===2&&blockSecondRead){started();await gate;}return structuredClone(samples);}if(op==='run'&&followRun)samples.forEach((s,i)=>{s.position=args.positions[i]+(typeof followRun==='function'?followRun(i):0);s.torque=1;});return true;}finally{transactions--;}}})});
 http.on('request',bridge.teachingPreview);
 await new Promise(r=>http.listen(0,'127.0.0.1',r));const host=`127.0.0.1:${http.address().port}`;
 t.after(async()=>{release();bridge.close();await new Promise(r=>http.close(r));});
 async function client(){const ws=new WebSocket(`ws://${host}/hardware-ws`,{origin:`http://${host}`});const messages=on(ws,'message');await once(ws,'open');const next=async()=>JSON.parse((await messages.next()).value[0].toString());await next();return{ws,next,async result(id){for(;;){const m=await next();if(m.type==='result'&&m.id===id)return m;}}};}
 return{host,client,calls,samples,readStarted,release,maxConcurrent:()=>maxConcurrent};
}

test('reject foreign origin; multiple local tabs share connection and can always Stop',async t=>{
 const f=await fixture(t);const bad=new WebSocket(`ws://${f.host}/hardware-ws`,{origin:'https://foreign.example'});bad.on('error',()=>{});const[,response]=await once(bad,'unexpected-response');assert.equal(response.statusCode,403);bad.terminate();
 const a=await f.client();a.ws.send(JSON.stringify({id:1,op:'connect'}));assert.equal((await a.result(1)).ok,true);
 assert.ok(f.calls.every(x=>['connect','read'].includes(x.op)));
 const b=await f.client();b.ws.send(JSON.stringify({id:2,op:'connect'}));assert.equal((await b.result(2)).ok,true);
 assert.equal(f.calls.filter(x=>x.op==='connect').length,1);
 b.ws.send(JSON.stringify({id:3,op:'stop'}));assert.equal((await b.result(3)).ok,true);
 assert.ok(f.calls.some(x=>x.op==='stop'));a.ws.terminate();b.ws.terminate();
});
test('Run is a direct request and all serial work stays sequential',async t=>{
 const f=await fixture(t);const a=await f.client();a.ws.send(JSON.stringify({id:1,op:'connect'}));await a.result(1);
 a.ws.send(JSON.stringify({id:2,op:'run',args:{angles:[30,0,0,0,0,0]}}));assert.equal((await a.result(2)).ok,true);assert.ok(f.calls.some(x=>x.op==='run'));
 a.ws.send(JSON.stringify({id:3,op:'stop'}));assert.equal((await a.result(3)).ok,true);assert.equal(f.maxConcurrent(),1);a.ws.terminate();
});
test('Stop from another local tab cancels queued Run and takes the next serial turn',async t=>{
 const f=await fixture(t,{blockSecondRead:true});const a=await f.client();a.ws.send(JSON.stringify({id:1,op:'connect'}));await a.result(1);await f.readStarted;
 const b=await f.client();
 a.ws.send(JSON.stringify({id:2,op:'run',args:{angles:[45,0,0,0,0,0]}}));b.ws.send(JSON.stringify({id:3,op:'stop'}));
 const cancelled=await a.result(2);assert.equal(cancelled.ok,false);assert.match(cancelled.error,/取消/);
 f.release();assert.equal((await b.result(3)).ok,true);assert.equal(f.calls.some(x=>x.op==='run'),false);assert.equal(f.calls[3].op,'stop');assert.equal(f.maxConcurrent(),1);a.ws.terminate();b.ws.terminate();
});

test('hardware XYZ request runs the real Python IK through a simulated serial transport',async t=>{
 const f=await fixture(t);const a=await f.client();a.ws.send(JSON.stringify({id:1,op:'connect'}));await a.result(1);
 a.ws.send(JSON.stringify({id:2,op:'run_xyz',args:{target_xyz_mm:[100,50,350],speed_mm_s:20}}));
 const result=await a.result(2);assert.equal(result.ok,true,result.error);assert.ok(result.data.inverseResult.error_mm<=2);assert.ok(f.calls.some(x=>x.op==='run'));
 const posture=[2048,1024,3072,3072,2105,2046];
 f.samples.forEach((sample,i)=>{sample.position=posture[i];});
 a.ws.send(JSON.stringify({id:3,op:'run_gamepad',args:{direction:[1,0,0],gripper:1,speed_mm_s:10}}));
 const jog=await a.result(3);
 assert.equal(jog.ok,true,jog.error);
 assert.ok(jog.data.inverseResult.error_mm<=2);
 assert.ok(f.calls.filter(x=>x.op==='run').at(-1).args.positions[5]>2048);
 // Joint 2 feedback is one encoder tick beyond its +96 degree software limit.
 f.samples[1].position=955;
 const writes=f.calls.filter(x=>x.op==='run').length;
 a.ws.send(JSON.stringify({id:4,op:'run_gamepad',args:{direction:[1,0,0],gripper:0,speed_mm_s:8}}));
 const blocked=await a.result(4);
 assert.equal(blocked.ok,true,blocked.error);
 assert.match(blocked.data.gamepadLimit,/限位/);
 assert.equal(f.calls.filter(x=>x.op==='run').length,writes);
 a.ws.send(JSON.stringify({id:5,op:'run_gamepad',args:{direction:[-1,0,0],gripper:0,speed_mm_s:8}}));
 const retreat=await a.result(5);
 assert.equal(retreat.ok,true,retreat.error);
 assert.equal(retreat.data.gamepadLimit,undefined);
 assert.equal(f.calls.filter(x=>x.op==='run').length,writes+1);
 assert.ok(f.calls.filter(x=>x.op==='run').at(-1).args.positions[1]>=956);
 a.ws.terminate();
});
test('Stop is acknowledged while IK is still computing, and the late solution cannot run',async t=>{
 let enter,finish;const entered=new Promise(r=>enter=r);const gate=new Promise(r=>finish=r);
 const f=await fixture(t,{kinematicsFactory:()=>({close(){},calculate:async()=>({xyz_mm:[0,0,0]}),inverse:async()=>{enter();await gate;return{success:true,angles_deg:[1,0,0,0,0,0]};}})});
 const a=await f.client();a.ws.send(JSON.stringify({id:1,op:'connect'}));await a.result(1);
 a.ws.send(JSON.stringify({id:2,op:'run_xyz',args:{target_xyz_mm:[1,0,0]}}));await entered;
 a.ws.send(JSON.stringify({id:3,op:'stop'}));assert.equal((await a.result(3)).ok,true);assert.ok(f.calls.some(x=>x.op==='stop'));assert.equal(f.calls.some(x=>x.op==='run'),false);
 finish();const cancelled=await a.result(2);assert.equal(cancelled.cancelled,true);assert.equal(f.calls.some(x=>x.op==='run'),false);a.ws.terminate();
});

test('a device alarm cancels all queued goals and leaves read/Stop available',async t=>{
 const f=await fixture(t,{blockSecondRead:true});const a=await f.client();
 a.ws.send(JSON.stringify({id:1,op:'connect'}));await a.result(1);await f.readStarted;
 a.ws.send(JSON.stringify({id:2,op:'run',args:{angles:[30,0,0,0,0,0]}}));
 a.ws.send(JSON.stringify({id:3,op:'run_xyz',args:{target_xyz_mm:[100,50,350],continuous:true}}));
 // A separate tab observes the shared connection after the two messages are queued.
 const b=await f.client();f.samples[2].status=32;f.samples[2].position=3206;f.release();
 const first=await a.result(3);assert.equal(first.cancelled,true);assert.match(first.error,/报警/);
 // Cancellation broadcasts may arrive in reverse queue order, so inspect the wire separately above.
 assert.equal(f.calls.some(x=>x.op==='run'),false);
 b.ws.send(JSON.stringify({id:4,op:'stop'}));const stopped=await b.result(4);
 assert.equal(stopped.ok,true);assert.equal(stopped.data.samples[2].position,3206);
 assert.equal(stopped.data.deviceFaults[0].code,32);assert.equal(stopped.data.readErrorCount,0);
 assert.equal(f.maxConcurrent(),1);a.ws.terminate();b.ws.terminate();
});

test('standby replaces queued motion and sends the saved pose through the serial lane',async t=>{
 const f=await fixture(t,{blockSecondRead:true});const a=await f.client();
 a.ws.send(JSON.stringify({id:1,op:'connect'}));await a.result(1);await f.readStarted;
 a.ws.send(JSON.stringify({id:2,op:'run',args:{angles:[40,0,0,0,0,0]}}));
 a.ws.send(JSON.stringify({id:3,op:'standby',args:{speed_deg_s:12}}));
 const cancelled=await a.result(2);assert.equal(cancelled.cancelled,true);assert.match(cancelled.error,/待机/);
 f.release();const returned=await a.result(3);assert.equal(returned.ok,true,returned.error);
 const goals=f.calls.filter(x=>x.op==='run');assert.equal(goals.length,1);
 assert.deepEqual(goals[0].args.positions,[2048,1024,3072,3072,2105,2048]);assert.deepEqual(goals[0].args.speeds_deg_s,Array(6).fill(12));
 assert.equal(f.maxConcurrent(),1);a.ws.terminate();
});

test('Stop cancels queued standby and prevents a later return motion',async t=>{
 const f=await fixture(t,{blockSecondRead:true});const a=await f.client();
 a.ws.send(JSON.stringify({id:1,op:'connect'}));await a.result(1);await f.readStarted;
 a.ws.send(JSON.stringify({id:2,op:'standby'}));a.ws.send(JSON.stringify({id:3,op:'stop'}));
 assert.equal((await a.result(2)).cancelled,true);f.release();assert.equal((await a.result(3)).ok,true);
 assert.equal(f.calls.some(x=>x.op==='run'),false);assert.equal(f.maxConcurrent(),1);a.ws.terminate();
});

test('PID read/apply/restore work through the same serial lane without running any joint',async t=>{
 const f=await fixture(t);const a=await f.client();a.ws.send(JSON.stringify({id:1,op:'connect'}));await a.result(1);
 a.ws.send(JSON.stringify({id:2,op:'pid_set',args:{P:24,I:2,D:40}}));let result=await a.result(2);
 assert.equal(result.ok,true,result.error);assert.ok(result.data.pid.rows.every(row=>row.I===2));
 a.ws.send(JSON.stringify({id:3,op:'pid_read'}));assert.equal((await a.result(3)).ok,true);
 a.ws.send(JSON.stringify({id:4,op:'pid_restore'}));result=await a.result(4);assert.equal(result.ok,true);assert.ok(result.data.pid.rows.every(row=>row.I===0));
 assert.equal(f.calls.some(x=>['run','stop'].includes(x.op)),false);assert.equal(f.maxConcurrent(),1);a.ws.terminate();
});

test('Stop cancels queued PID editing so it cannot change gains after stopping',async t=>{
 const f=await fixture(t,{blockSecondRead:true});const a=await f.client();a.ws.send(JSON.stringify({id:1,op:'connect'}));await a.result(1);await f.readStarted;
 a.ws.send(JSON.stringify({id:2,op:'pid_set',args:{P:24,I:2,D:40}}));a.ws.send(JSON.stringify({id:3,op:'stop'}));
 assert.equal((await a.result(2)).cancelled,true);f.release();assert.equal((await a.result(3)).ok,true);
 assert.equal(f.calls.some(x=>x.op==='pid_set'),false);a.ws.terminate();
});

test('ACT start uses measured joint angles, previews cameras, and stays warm across stop/start',async t=>{
 let factoryCalls=0,resets=0,cameraCalls=0,sawAngles=null;
 const f=await fixture(t,{pollMs:5,actInferenceFactory:({onChunk,onCamera})=>{
  factoryCalls++;
  return {
   ready:Promise.resolve({device:'cpu',chunkSize:100,nActionSteps:100,actionFps:25}),
   updateState({angles}){
    sawAngles=angles;
    if(cameraCalls++===0)onCamera({fps:25,timestampsMs:{front:Date.now(),wrist:Date.now()},front:'AA==',wrist:'AA=='});
   },
   requestChunk(){onChunk({actions:[[0,0,0,0,0,0]],fresh:false,frameAt:Date.now(),stateAt:Date.now()});},
   reset(){resets++;return true;},
   close:async()=>{},
  };
 }});
 const a=await f.client();
 a.ws.send(JSON.stringify({id:1,op:'connect'}));assert.equal((await a.result(1)).ok,true);
 a.ws.send(JSON.stringify({id:2,op:'act_start',args:{model:'act-teleop-5000/checkpoints/005000/pretrained_model'}}));
 const started=await a.result(2);assert.equal(started.ok,true,started.error);
 for(let i=0;i<300&&f.calls.filter(x=>x.op==='act_target').length<1;i++)await new Promise(r=>setTimeout(r,10));
 assert.equal(f.calls.filter(x=>x.op==='act_target').length,1,'ACT action was not dispatched');
 assert.equal(sawAngles?.length,6);
 assert.ok(sawAngles.every(Number.isFinite),'ACT received non-finite measured angles');
 a.ws.send(JSON.stringify({id:3,op:'act_stop'}));const stopped=await a.result(3);assert.equal(stopped.ok,true,stopped.error);
 a.ws.send(JSON.stringify({id:4,op:'act_start',args:{model:'act-teleop-5000/checkpoints/005000/pretrained_model'}}));
 const restarted=await a.result(4);assert.equal(restarted.ok,true,restarted.error);
 for(let i=0;i<300&&f.calls.filter(x=>x.op==='act_target').length<2;i++)await new Promise(r=>setTimeout(r,10));
 assert.equal(f.calls.filter(x=>x.op==='act_target').length,2,'warm ACT restart did not dispatch');
 assert.equal(factoryCalls,1,'ACT model/cameras were restarted instead of reused');
 assert.ok(resets>=2);
 a.ws.send(JSON.stringify({id:5,op:'act_release'}));assert.equal((await a.result(5)).ok,true);
 a.ws.terminate();
});
