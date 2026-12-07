export function setupActRuntimePanel(request, stopManualControls) {
  const el=id=>document.getElementById(id);
  const start=el('actInferenceStart'), stop=el('actInferenceStop');
  const status=el('actInferenceStatus');
  let state={}, busy=false, error='';
  function render(){
    const running=!!state.actRun;
    start.disabled=!state.online||!state.connected||!state.owned||busy||running||
      state.running||state.planning||!!state.deviceFaults?.length||!!state.stopWarning;
    stop.disabled=!state.online||!state.owned||!running||busy;
    start.hidden=running;
    stop.hidden=!running;
    status.textContent=running
      ? (state.actRun.error||({
          starting:'正在加载 ACT checkpoint 并打开双摄…',
          running:`ACT 正在运行 · 计划点 ${state.actRun.queued}`,
          stopping:'正在停止 ACT…',
        }[state.actRun.phase]||'ACT 正在运行'))
      : error || (!state.connected?'连接机械臂后可以启动 ACT 推理。':
        '使用本地五千步 checkpoint、前视与腕部相机。点击开始后模型直接控制从臂。');
  }
  async function run(op){
    busy=true;error='';render();
    if(op==='act_start')stopManualControls();
    try{await request(op);}
    catch(e){error=e.message;}
    finally{busy=false;render();}
  }
  start.addEventListener('click',()=>void run('act_start'));
  stop.addEventListener('click',()=>void run('act_stop'));
  return {
    update(snapshot){state=snapshot;render();},
    receive(message){if(message.type==='act-run'&&message.phase==='stopped')error=message.message||'';},
    disconnected(){state={};error='本地服务已断开。';render();},
  };
}
