import test from 'node:test';
import assert from 'node:assert/strict';
import {createServer} from 'node:http';
import {once,on} from 'node:events';
import {WebSocket} from 'ws';
import {attachHardwareServer} from '../hardwareServer.js';
import {targetPositions} from '../hardwareController.js';
async function fixture(t,{blockSecondRead=false,kinematicsFactory,recordingFactory,replayLoader,followRun=false}={}){
 const http=createServer();const calls=[];let reads=0;let transactions=0;let maxConcurrent=0;
 const samples=Array.from({length:6},(_,i)=>({id:i+1,position:2048,voltage:6.9,status:0,torque:0}));
 let release;const gate=new Promise(r=>release=r);let started;const readStarted=new Promise(r=>started=r);
 const bridge=attachHardwareServer(http,{pollMs:10,kinematicsFactory,recordingFactory,replayLoader,ioFactory:()=>({close(){},async call(op,args){calls.push({op,args});transactions++;maxConcurrent=Math.max(maxConcurrent,transactions);try{if(op==='read'){if(++reads===2&&blockSecondRead){started();await gate;}return structuredClone(samples);}if(op==='run'&&followRun)samples.forEach((sample,i)=>{sample.position=args.positions[i]+(typeof followRun==='function'?followRun(i):0);sample.torque=1;});return true;}finally{transactions--;}}})});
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
 const result=await a.result(2);assert.equal(result.ok,true,result.error);assert.ok(result.data.inverseResult.error_mm<=2);assert.ok(f.calls.some(x=>x.op==='run'));a.ws.terminate();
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

test('one-click teaching replay sends recorded six-axis targets in order and reports completion', {timeout:3000}, async t=>{
 const poses=[[0,0,-100.9,0,5,0],[.2,0,-101,0,5,.2],[.1,0,-100.8,0,5,0]];
 const recorded=structuredClone(poses);
 recorded[1][2]=-101.5;
 const f=await fixture(t,{followRun:i=>i===1?8:i===3?-7:0,replayLoader:()=>({name:'episode-test',rows:recorded.map((angle_deg,i)=>({angle_deg,timestamp_ms:1000+50*i}))})});
 targetPositions(poses[0]).forEach((position,i)=>{f.samples[i].position=position;});
 const a=await f.client();
 const call=async(id,op)=>{a.ws.send(JSON.stringify({id,op}));return a.result(id);};
 assert.equal((await call(1,'connect')).ok,true);
 assert.equal((await call(2,'teach_release')).data.teaching,true);
 const start=await call(3,'teach_replay');
 assert.equal(start.data.teaching,false);
 assert.equal(start.data.teachReplay.active,true);
 assert.equal(start.data.teachReplay.adjustedFrames,1);
 assert.equal(start.data.teachReplay.maxLimitAdjustmentDeg,.5);
 let state;
 do { state=await a.next(); } while(state.teachReplay?.phase!=='done');
 const runs=f.calls.filter(call=>call.op==='run');
 assert.deepEqual(runs.map(call=>call.args.positions),poses.map(targetPositions));
 assert.ok(runs.every(call=>call.args.speeds_deg_s.every(speed=>speed>0&&speed<=20)));
 assert.equal(f.calls.filter(call=>call.op==='teach_exit').length,1);
});

test('replay validates every target before motion, and Stop cancels the remaining trajectory', {timeout:3000}, async t=>{
 const rows=[{angle_deg:[5,0,0,0,5,0],timestamp_ms:1000},{angle_deg:[8,0,0,0,5,0],timestamp_ms:1050}];
 const f=await fixture(t,{replayLoader:()=>({name:'episode-test',rows})});
 const a=await f.client();
 const call=async(id,op)=>{a.ws.send(JSON.stringify({id,op}));return a.result(id);};
 await call(1,'connect');
 rows[1].angle_deg[0]=95.8;
 assert.match((await call(2,'teach_replay')).error,/第 2 帧.*限位.*0\.800°/);
 assert.ok(!f.calls.some(call=>call.op==='run'));
 rows[1].angle_deg[0]=8;
 assert.equal((await call(3,'teach_replay')).data.teachReplay.active,true);
 assert.equal((await call(4,'stop')).ok,true);
 let state;
 do { state=await a.next(); } while(state.teachReplay?.phase!=='stopped');
 assert.deepEqual(f.calls.filter(call=>call.op==='run').map(call=>call.args.positions),[targetPositions(rows[0].angle_deg)]);
 assert.ok(f.calls.some(call=>call.op==='stop'));
});

test('fully manual teaching records encoder changes and prevents motor writes until explicit exit',async t=>{
 const captured=[];
 let episode=0;
 const f=await fixture(t,{recordingFactory:async()=>({
   name:`fake-${++episode}`,
   frames:{front:'frames/front/000001.jpg',wrist:'frames/wrist/000001.jpg'},
   preview(view){return Buffer.from([0xff,0xd8,view==='front'?0:1,0xff,0xd9]);},
   add(_time,samples){captured.push(samples.map(s=>s.position));return captured.length;},
   async finish(reason,{discarded=false}={}){return {name:this.name,count:captured.length,discarded,error:reason||''};},
 })});
 const a=await f.client();
 const call=async(id,op,args)=>{a.ws.send(JSON.stringify({id,op,args}));return a.result(id);};
 assert.equal((await call(1,'connect')).ok,true);
 assert.equal((await call(2,'teach_release')).data.teaching,true);
 assert.equal(f.calls.filter(item=>item.op==='teach_release').length,1);
 const recording=await call(3,'teach_start');
 assert.equal(recording.data.teachingRecording,true);
 assert.equal(recording.data.teachFrames.wrist,'frames/wrist/000001.jpg');
 const image=await fetch(`http://${f.host}/teaching-preview.jpg`);
 assert.equal(image.headers.get('content-type'),'image/jpeg');
 assert.deepEqual([...new Uint8Array(await image.arrayBuffer())],[0xff,0xd8,0,0xff,0xd9]);
 const wrist=await fetch(`http://${f.host}/teaching-preview.jpg?view=wrist`);
 assert.deepEqual([...new Uint8Array(await wrist.arrayBuffer())],[0xff,0xd8,1,0xff,0xd9]);
 f.samples[5].position=2180;
 await new Promise(resolve=>setTimeout(resolve,70));
 assert.ok(captured.some(row=>row[5]===2180));
 assert.equal((await call(4,'run',{angles:Array(6).fill(0)})).ok,false);
 const retry=await call(7,'teach_retry');
 assert.equal(retry.data.teaching,true);
 assert.equal(retry.data.teachingRecording,false);
 assert.equal(retry.data.teachResult.discarded,true);
 assert.equal(retry.data.teachResult.name,'fake-1');
 assert.ok(retry.data.samples.every(s=>s.torque===0));
 assert.equal((await call(8,'teach_retry')).ok,false);
 assert.equal((await call(9,'teach_start')).data.teachingRecording,true);
 const saved=await call(5,'stop');
 assert.equal(saved.data.teaching,true);
 assert.equal(saved.data.teachingRecording,false);
 assert.equal(saved.data.teachResult.name,'fake-2');
 assert.equal(saved.data.teachResult.discarded,false);
 assert.ok(!f.calls.some(call=>['run','stop'].includes(call.op)));
 assert.equal((await fetch(`http://${f.host}/teaching-preview.jpg`)).status,404);
 assert.equal((await call(6,'teach_exit')).data.teaching,false);
 a.ws.terminate();
});
