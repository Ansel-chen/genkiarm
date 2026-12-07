import { spawn } from 'node:child_process';
import { createInterface } from 'node:readline';
import { fileURLToPath } from 'node:url';

export function createActInference({ checkpoint, onChunk, onError, onCamera, fps = 30, testCamera = false }) {
  const py = process.env.GENKI_ACT_PYTHON || '/home/chen/anaconda3/envs/LeRobot/bin/python';
  const script = fileURLToPath(new URL('./python/act_inference.py', import.meta.url));
  const cameraScript = fileURLToPath(new URL('./python/teaching_camera.py', import.meta.url));
  let stop = false, cameraChild, policyChild, cameraReader, policyReader, firstError;
  let cameraClosed, policyClosed;
  let busy = false, requested = false, latestState, cameraPair, serial = 0;

  function fail(message) {
    if (stop || firstError) return;
    firstError = message;
    onError(message);
    void close();
  }
  policyChild = spawn(py, ['-B','-u',script,checkpoint], {stdio:['pipe','pipe','pipe']});
  let stderr = '';
  policyChild.stderr.on('data', bytes => { stderr=(stderr+bytes).slice(-2500); });
  policyReader=createInterface({input:policyChild.stdout});
  const policyReady = new Promise((resolve,reject)=>{
    let settled=false;
    const finish=(callback,value)=>{
      if(settled)return;
      settled=true;
      clearTimeout(timer);
      callback(value);
    };
    const timer=setTimeout(()=>finish(reject,new Error('ACT 模型加载超时')),90000);
    policyReader.on('line',line=>{
      let message;try{message=JSON.parse(line)}catch{return}
      if(message.ready){finish(resolve,message);return}
      if(message.error){busy=false;const error=new Error(message.error);finish(reject,error);fail(error.message);return}
      busy=false;
      if(Array.isArray(message.actions))onChunk({
        actions:message.actions,sequence:message.sequence,fresh:message.fresh===true,
        frameAt:message.frame_at,stateAt:message.state_at,
      });
    });
    policyChild.once('error',error=>{finish(reject,error);fail(error.message)});
    policyChild.once('close',code=>{if(!stop){const message=stderr.trim()||`ACT 推理进程退出 (${code})`;finish(reject,new Error(message));fail(message)}});
  });
  cameraChild=spawn(process.env.GENKI_CAMERA_PYTHON||'/usr/bin/python3',
    ['-B','-u',cameraScript,'--preview-pair','--fps',String(fps),...(testCamera?['--test-source']:[])],
    {stdio:['ignore','pipe','pipe']});
  cameraReader=createInterface({input:cameraChild.stdout});
  let cameraError='';
  cameraChild.stderr.on('data',bytes=>{cameraError=(cameraError+bytes).slice(-1800)});
  cameraReader.on('line',line=>{
    if(stop)return;
    let frame;try{frame=JSON.parse(line)}catch{return}
    // A retry is the camera's normal 30→25 FPS fallback on this hardware, not a
    // disconnect: teaching_camera.py keeps reopening both cameras and only exits
    // after its whole retry budget is spent. The child's close handler below
    // reports that real failure with the camera's stderr.
    if(frame.retry)return;
    if(!frame.front||!frame.wrist)return;
    cameraPair={front:frame.front,wrist:frame.wrist,
      timestampMs:(frame.timestamps_ms.front+frame.timestamps_ms.wrist)/2,
      timestampsMs:frame.timestamps_ms};
    onCamera({fps:frame.fps,timestampsMs:frame.timestamps_ms});
  });
  cameraChild.once('error',error=>fail(error.message));
  cameraChild.once('close',code=>{if(!stop)fail(cameraError.trim()||`双摄进程退出 (${code})`)});
  policyClosed=new Promise(resolve=>policyChild.once('close',resolve));
  cameraClosed=new Promise(resolve=>cameraChild.once('close',resolve));

  void policyReady.catch(error=>fail(error.message));

  function updateState(state) { latestState=state; }
  function inferLatest() {
    if(stop||busy||!requested||!latestState||!cameraPair||policyChild.exitCode!==null) return;
    if(Date.now()-latestState.updatedAt>500) return;
    busy=true;
    requested=false;
    policyChild.stdin.write(JSON.stringify({
      sequence:++serial, state:latestState.angles, state_at:latestState.updatedAt,
      front:cameraPair.front,wrist:cameraPair.wrist, frame_at:cameraPair.timestampMs,
      timestamps_ms:cameraPair.timestampsMs,
    })+'\n',error=>{if(error)fail(error.message)});
  }
  function requestChunk() {
    if(stop||busy)return;
    requested=true;
    inferLatest();
  }
  async function close() {
    if(stop)return;
    stop=true;
    for(const child of [cameraChild,policyChild]) if(child&&!child.killed)child.kill('SIGTERM');
    const force=setTimeout(()=>{for(const child of [cameraChild,policyChild])if(child?.exitCode===null)child.kill('SIGKILL')},1500);
    await Promise.all([cameraClosed,policyClosed]);
    clearTimeout(force);
    cameraReader?.close();policyReader?.close();
  }
  return {ready:policyReady,updateState,requestChunk,close,get error(){return firstError;}};
}
