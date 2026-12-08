import { spawn } from 'node:child_process';
import { createInterface } from 'node:readline';
import { fileURLToPath } from 'node:url';

const DEFAULT_TASK = 'u盘放入盒中';

export function createPi05Inference({
  checkpoint, task = DEFAULT_TASK, onChunk, onError, onCamera, fps = 30, testCamera = false,
}) {
  const py = process.env.GENKI_PI05_PYTHON || '/home/chen/anaconda3/envs/pi05/bin/python';
  const script = fileURLToPath(new URL('./python/pi05_inference.py', import.meta.url));
  const cameraScript = fileURLToPath(new URL('./python/teaching_camera.py', import.meta.url));
  let stop = false, closing = null, cameraChild, policyChild, cameraReader, policyReader, firstError;
  let cameraClosed, policyClosed;
  let busy = false, requested = false, latestState, cameraPair, serial = 0;
  let ready = false, epoch = 0, inFlight = null;
  let currentTask = typeof task === 'string' && task.trim() ? task.trim() : DEFAULT_TASK;

  function report(message, recoverable = false) {
    if (stop) return;
    if (!recoverable) {
      if (firstError) return;
      firstError = message;
      onError(message, { recoverable: false });
      void close();
      return;
    }
    onError(message, { recoverable: true });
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
    const timer=setTimeout(()=>{const error=new Error('pi0.5 模型加载超时');finish(reject,error);report(error.message,false);},180000);
    policyReader.on('line',line=>{
      let message;try{message=JSON.parse(line)}catch{return}
      if(message.ready){ready=true;finish(resolve,message);return}
      if(message.error){
        const error=new Error(message.error);
        if(!ready){finish(reject,error);report(error.message,false);return}
        if(!inFlight || message.sequence===inFlight.sequence || message.sequence===undefined){
          busy=false;inFlight=null;report(error.message,true);
        }
        return;
      }
      if(message.reset)return;
      if(!inFlight || message.sequence!==inFlight.sequence)return;
      const requestEpoch=inFlight.epoch;inFlight=null;busy=false;
      if(requestEpoch!==epoch)return;
      if(Array.isArray(message.actions))onChunk({
        actions:message.actions,sequence:message.sequence,fresh:message.fresh===true,
        frameAt:message.frame_at,stateAt:message.state_at,
      });
    });
    policyChild.once('error',error=>{finish(reject,error);report(error.message,false)});
    policyChild.once('close',code=>{if(!stop){const message=stderr.trim()||`pi0.5 推理进程退出 (${code})`;finish(reject,new Error(message));report(message,false)}});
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
    if(frame.retry)return;
    if(!frame.front||!frame.wrist)return;
    cameraPair={front:frame.front,wrist:frame.wrist,
      timestampMs:(frame.timestamps_ms.front+frame.timestamps_ms.wrist)/2,
      timestampsMs:frame.timestamps_ms};
    onCamera({fps:frame.fps,timestampsMs:frame.timestamps_ms,front:frame.front,wrist:frame.wrist});
  });
  cameraChild.once('error',error=>report(error.message,false));
  cameraChild.once('close',code=>{if(!stop)report(cameraError.trim()||`双摄进程退出 (${code})`,false)});
  policyClosed=new Promise(resolve=>policyChild.once('close',resolve));
  cameraClosed=new Promise(resolve=>cameraChild.once('close',resolve));

  void policyReady.catch(error=>report(error.message,false));

  function updateState(state) { latestState=state; }
  function setTask(value) {
    if (typeof value === 'string' && value.trim()) currentTask = value.trim();
  }
  function inferLatest() {
    if(stop||busy||!requested||!latestState||!cameraPair||policyChild.exitCode!==null) return;
    if(Date.now()-latestState.updatedAt>500) return;
    busy=true;
    requested=false;
    const sequence=++serial;
    inFlight={sequence,epoch};
    policyChild.stdin.write(JSON.stringify({
      sequence, state:latestState.angles, state_at:latestState.updatedAt,
      front:cameraPair.front, wrist:cameraPair.wrist, frame_at:cameraPair.timestampMs,
      timestamps_ms:cameraPair.timestampsMs, task:currentTask,
    })+'\n',error=>{if(error)report(error.message,false)});
  }
  function requestChunk() {
    if(stop||busy)return;
    requested=true;
    inferLatest();
  }
  function reset() {
    if(stop)return false;
    epoch++;
    busy=false;requested=false;inFlight=null;
    if(policyChild.exitCode!==null)return false;
    try{policyChild.stdin.write(JSON.stringify({reset:true})+'\n');return true}catch{return false}
  }
  async function close() {
    if(closing)return closing;
    stop=true;
    closing=(async()=>{
      for(const child of [cameraChild,policyChild]) if(child&&!child.killed)child.kill('SIGTERM');
      const force=setTimeout(()=>{for(const child of [cameraChild,policyChild])if(child?.exitCode===null)child.kill('SIGKILL')},1500);
      await Promise.all([cameraClosed,policyClosed]);
      clearTimeout(force);
      cameraReader?.close();policyReader?.close();
    })();
    return closing;
  }
  return {ready:policyReady,updateState,setTask,requestChunk,reset,close,get error(){return firstError;}};
}
